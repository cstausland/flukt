// Packing a configuration into a Functional Mock-up Unit (FMI 2.0 and 3.0, co-simulation). The
// FMU's library is bindings/fmi/flukt_fmu.cpp; this writes its model description and resources.

#include <flukt/core/error.hpp>
#include <flukt/core/units.hpp>
#include <flukt/io/files.hpp>
#include <flukt/io/fmu.hpp>
#include <flukt/io/output.hpp>
#include <flukt/io/sha256.hpp>
#include <flukt/io/tables.hpp>
#include <flukt/models/plugins.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/version.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace flukt {

namespace {

namespace fs = std::filesystem;

fs::path to_path(const std::string& s) {
    return fs::path(std::u8string(s.begin(), s.end()));
}

std::string from_path(const fs::path& p) {
    const std::u8string u = p.generic_u8string();
    return std::string(u.begin(), u.end());
}

std::string read_file(const fs::path& p, const std::string& what) {
    std::ifstream in(p, std::ios::binary);
    if (!in) {
        throw Error("cannot read " + what + " '" + from_path(p) + "'");
    }
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
}

// ---------------------------------------------------------------------------------------------
// ZIP

std::uint32_t crc32(std::string_view data) {
    static const std::array<std::uint32_t, 256> table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) != 0 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            }
            t[i] = c;
        }
        return t;
    }();
    std::uint32_t c = 0xFFFFFFFFu;
    for (char ch : data) {
        c = table[(c ^ static_cast<unsigned char>(ch)) & 0xFFu] ^ (c >> 8);
    }
    return c ^ 0xFFFFFFFFu;
}

void put16(std::string& out, std::uint32_t v) {
    out += static_cast<char>(v & 0xFFu);
    out += static_cast<char>((v >> 8) & 0xFFu);
}

void put32(std::string& out, std::uint32_t v) {
    put16(out, v & 0xFFFFu);
    put16(out, v >> 16);
}

// ---------------------------------------------------------------------------------------------
// The files a configuration reads

/// Reads from the disk, relative to the configuration's folder, and keeps every file read under
/// the name that a MemoryFileProvider finds it by.
class BundleFiles final : public FileProvider {
public:
    explicit BundleFiles(std::string root) : root_(std::move(root)) {}

    std::string read(const std::string& path, const std::string& base_dir) const override {
        const std::string base = base_dir.empty() ? root_ : resolve_path(base_dir, root_);
        std::string content = DiskFileProvider().read(path, base);
        files_[resolve_path(path, base_dir)] = content;
        return content;
    }

    const std::map<std::string, std::string>& files() const noexcept { return files_; }

private:
    std::string root_;
    mutable std::map<std::string, std::string> files_;
};

// ---------------------------------------------------------------------------------------------
// The model description

std::string xml(std::string_view s) {
    std::string out;
    for (char c : s) {
        switch (c) {
        case '&':
            out += "&amp;";
            break;
        case '<':
            out += "&lt;";
            break;
        case '>':
            out += "&gt;";
            break;
        case '"':
            out += "&quot;";
            break;
        case '\'':
            out += "&apos;";
            break;
        default:
            out += c;
        }
    }
    return out;
}

std::string number_text(double v) {
    std::string out;
    append_number(out, v);
    return out;
}

struct FmuVariable {
    std::string name;
    std::string causality; // "input", "parameter", "output"
    std::string unit;
    std::string description;
    double start = 0.0;
    unsigned reference = 0;
};

/// Unit definitions: each unit's SI base units, where they are whole powers.
std::string unit_definitions(const std::vector<FmuVariable>& variables) {
    std::set<std::string> units;
    for (const FmuVariable& v : variables) {
        if (!v.unit.empty()) {
            units.insert(v.unit);
        }
    }
    if (units.empty()) {
        return {};
    }
    static const std::array<const char*, 8> base{"m", "kg", "s", "A", "K", "mol", "cd", "rad"};
    std::string out = "  <UnitDefinitions>\n";
    for (const std::string& u : units) {
        out += "    <Unit name=\"" + xml(u) + "\">";
        const auto parsed = parse_unit(u);
        bool whole = parsed.has_value();
        for (int d : parsed ? parsed->dimension : std::array<int, 8>{}) {
            whole = whole && d % 2 == 0;
        }
        if (whole) {
            out += "<BaseUnit";
            for (std::size_t k = 0; k < base.size(); ++k) {
                if (parsed->dimension[k] != 0) {
                    out += std::string(" ") + base[k] + "=\"" +
                           std::to_string(parsed->dimension[k] / 2) + "\"";
                }
            }
            if (parsed->scale != 1.0) {
                out += " factor=\"" + number_text(parsed->scale) + "\"";
            }
            if (parsed->offset != 0.0) {
                out += " offset=\"" + number_text(parsed->offset) + "\"";
            }
            out += "/>";
        }
        out += "</Unit>\n";
    }
    return out + "  </UnitDefinitions>\n";
}

std::string default_experiment(const FmuOptions& o) {
    std::string out = "  <DefaultExperiment startTime=\"0\"";
    if (std::isfinite(o.stop_time)) {
        out += " stopTime=\"" + number_text(o.stop_time) + "\"";
    }
    if (std::isfinite(o.step)) {
        out += " stepSize=\"" + number_text(o.step) + "\"";
    }
    return out + "/>\n";
}

std::string description_fmi2(const FmuOptions& o, const std::string& name,
                             const std::string& identifier, const std::string& guid,
                             const std::string& description,
                             const std::vector<FmuVariable>& variables) {
    std::string out =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<fmiModelDescription fmiVersion=\"2.0\" modelName=\"" + xml(name) + "\" guid=\"" + guid +
        "\" description=\"" + xml(description) + "\" generationTool=\"Flukt " +
        std::string(version()) + "\" variableNamingConvention=\"flat\" "
        "numberOfEventIndicators=\"0\">\n"
        "  <CoSimulation modelIdentifier=\"" + identifier +
        "\" canHandleVariableCommunicationStepSize=\"true\" canInterpolateInputs=\"false\" "
        "canBeInstantiatedOnlyOncePerProcess=\"false\" canNotUseMemoryManagementFunctions=\"true\" "
        "canGetAndSetFMUstate=\"false\" canSerializeFMUstate=\"false\" "
        "providesDirectionalDerivative=\"false\"/>\n";
    out += unit_definitions(variables);
    out += default_experiment(o);
    out += "  <ModelVariables>\n";
    for (const FmuVariable& v : variables) {
        out += "    <ScalarVariable name=\"" + xml(v.name) + "\" valueReference=\"" +
               std::to_string(v.reference) + "\" description=\"" + xml(v.description) +
               "\" causality=\"" + v.causality + "\" variability=\"" +
               (v.causality == "parameter" ? "fixed" : "continuous") + "\"" +
               (v.causality == "parameter" ? " initial=\"exact\"" : "") + ">";
        out += "<Real";
        if (v.causality != "output") {
            out += " start=\"" + number_text(v.start) + "\"";
        }
        if (!v.unit.empty()) {
            out += " unit=\"" + xml(v.unit) + "\"";
        }
        out += "/></ScalarVariable>\n";
    }
    out += "  </ModelVariables>\n  <ModelStructure>\n";
    std::string outputs;
    for (std::size_t i = 0; i < variables.size(); ++i) {
        if (variables[i].causality == "output") {
            outputs += "      <Unknown index=\"" + std::to_string(i + 1) + "\"/>\n";
        }
    }
    if (!outputs.empty()) {
        out += "    <Outputs>\n" + outputs + "    </Outputs>\n";
        out += "    <InitialUnknowns>\n" + outputs + "    </InitialUnknowns>\n";
    }
    out += "  </ModelStructure>\n</fmiModelDescription>\n";
    return out;
}

std::string description_fmi3(const FmuOptions& o, const std::string& name,
                             const std::string& identifier, const std::string& token,
                             const std::string& description,
                             const std::vector<FmuVariable>& variables) {
    std::string out =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<fmiModelDescription fmiVersion=\"3.0\" modelName=\"" + xml(name) +
        "\" instantiationToken=\"" + token + "\" description=\"" + xml(description) +
        "\" generationTool=\"Flukt " + std::string(version()) +
        "\" variableNamingConvention=\"flat\">\n"
        "  <CoSimulation modelIdentifier=\"" + identifier +
        "\" canHandleVariableCommunicationStepSize=\"true\" canGetAndSetFMUState=\"false\" "
        "canSerializeFMUState=\"false\" providesDirectionalDerivatives=\"false\" "
        "providesAdjointDerivatives=\"false\" providesIntermediateUpdate=\"false\" "
        "canReturnEarlyAfterIntermediateUpdate=\"false\" hasEventMode=\"false\"/>\n";
    // The time, in seconds, is a variable too.
    std::vector<FmuVariable> with_time = variables;
    with_time.push_back({"time", "independent", "s", "", 0.0, 0});
    out += unit_definitions(with_time);
    out += default_experiment(o);
    out += "  <ModelVariables>\n";
    out += "    <Float64 name=\"time\" valueReference=\"0\" causality=\"independent\" "
           "variability=\"continuous\" description=\"Simulation time\" unit=\"s\"/>\n";
    for (const FmuVariable& v : variables) {
        out += "    <Float64 name=\"" + xml(v.name) + "\" valueReference=\"" +
               std::to_string(v.reference) + "\" description=\"" + xml(v.description) +
               "\" causality=\"" + v.causality + "\" variability=\"" +
               (v.causality == "parameter" ? "fixed" : "continuous") + "\"";
        if (v.causality != "output") {
            out += " start=\"" + number_text(v.start) + "\"";
        }
        if (!v.unit.empty()) {
            out += " unit=\"" + xml(v.unit) + "\"";
        }
        out += "/>\n";
    }
    out += "  </ModelVariables>\n  <ModelStructure>\n";
    for (const FmuVariable& v : variables) {
        if (v.causality == "output") {
            out += "    <Output valueReference=\"" + std::to_string(v.reference) + "\"/>\n";
        }
    }
    for (const FmuVariable& v : variables) {
        if (v.causality == "output") {
            out += "    <InitialUnknown valueReference=\"" + std::to_string(v.reference) +
                   "\"/>\n";
        }
    }
    out += "  </ModelStructure>\n</fmiModelDescription>\n";
    return out;
}

/// The platform's folder under binaries/, and its library's extension.
std::pair<std::string, std::string> platform(int fmi) {
#if defined(_WIN32)
#if defined(_M_ARM64) || defined(__aarch64__)
    return {fmi == 2 ? "win64" : "aarch64-windows", ".dll"};
#elif defined(_WIN64)
    return {fmi == 2 ? "win64" : "x86_64-windows", ".dll"};
#else
    return {fmi == 2 ? "win32" : "x86-windows", ".dll"};
#endif
#elif defined(__APPLE__)
#if defined(__aarch64__) || defined(__arm64__)
    return {fmi == 2 ? "darwin64" : "aarch64-darwin", ".dylib"};
#else
    return {fmi == 2 ? "darwin64" : "x86_64-darwin", ".dylib"};
#endif
#else
#if defined(__aarch64__)
    return {fmi == 2 ? "linux64" : "aarch64-linux", ".so"};
#else
    return {fmi == 2 ? "linux64" : "x86_64-linux", ".so"};
#endif
#endif
}

std::string stem_of(const std::string& path) {
    std::string name = from_path(to_path(path).filename());
    for (const char* ext : {".jsonc", ".json"}) {
        if (name.size() > std::string(ext).size() && name.ends_with(ext)) {
            return name.substr(0, name.size() - std::string(ext).size());
        }
    }
    return name;
}

} // namespace

std::string zip_archive(const std::vector<std::pair<std::string, std::string>>& files) {
    std::string out;
    std::string directory;
    for (const auto& [name, content] : files) {
        if (content.size() >= 0xFFFFFFFFull || out.size() >= 0xFFFFFFFFull) {
            throw Error("the FMU is too large for a ZIP file without its 64-bit extension");
        }
        const std::uint32_t crc = crc32(content);
        const auto size = static_cast<std::uint32_t>(content.size());
        const auto offset = static_cast<std::uint32_t>(out.size());
        // A local file header: stored, 1980-01-01 00:00, UTF-8 names.
        put32(out, 0x04034b50u);
        put16(out, 20);
        put16(out, 0x0800);
        put16(out, 0);
        put16(out, 0);
        put16(out, 0x21);
        put32(out, crc);
        put32(out, size);
        put32(out, size);
        put16(out, static_cast<std::uint32_t>(name.size()));
        put16(out, 0);
        out += name;
        out += content;
        // Its entry in the central directory.
        put32(directory, 0x02014b50u);
        put16(directory, 20);
        put16(directory, 20);
        put16(directory, 0x0800);
        put16(directory, 0);
        put16(directory, 0);
        put16(directory, 0x21);
        put32(directory, crc);
        put32(directory, size);
        put32(directory, size);
        put16(directory, static_cast<std::uint32_t>(name.size()));
        put16(directory, 0);
        put16(directory, 0);
        put16(directory, 0);
        put16(directory, 0);
        put32(directory, 0);
        put32(directory, offset);
        directory += name;
    }
    const auto start = static_cast<std::uint32_t>(out.size());
    out += directory;
    put32(out, 0x06054b50u);
    put16(out, 0);
    put16(out, 0);
    put16(out, static_cast<std::uint32_t>(files.size()));
    put16(out, static_cast<std::uint32_t>(files.size()));
    put32(out, static_cast<std::uint32_t>(directory.size()));
    put32(out, start);
    put16(out, 0);
    return out;
}

std::string find_fmu_binary(const std::string& program_path) {
    std::string given;
#if defined(_WIN32)
    char* value = nullptr;
    std::size_t size = 0;
    if (_dupenv_s(&value, &size, "FLUKT_FMU_BINARY") == 0 && value != nullptr) {
        given = value;
        std::free(value);
    }
#else
    if (const char* value = std::getenv("FLUKT_FMU_BINARY"); value != nullptr) {
        given = value;
    }
#endif
    if (!given.empty()) {
        return given;
    }
    const std::string ext = platform(2).second;
    const fs::path dir = to_path(program_path).parent_path();
    for (const fs::path& candidate : {dir / ("flukt_fmu" + ext), dir / ".." / "lib" / ("flukt_fmu" + ext)}) {
        std::error_code ec;
        if (fs::is_regular_file(candidate, ec)) {
            return from_path(candidate.lexically_normal());
        }
    }
    return {};
}

FmuReport export_fmu(const FmuOptions& o) {
    if (o.fmi_version != 2 && o.fmi_version != 3) {
        throw Error("an FMU is of FMI version 2 or 3, not " + std::to_string(o.fmi_version));
    }
    if (o.binary.empty()) {
        throw Error("Flukt's FMU library (flukt_fmu" + platform(2).second +
                    ") was not found; give it, or build it with Flukt");
    }
    const fs::path config_path = fs::absolute(to_path(o.configuration));
    const std::string root = from_path(config_path.parent_path());
    const std::string text = read_file(config_path, "the configuration");
    const std::string name = o.model_name.empty() ? stem_of(o.configuration) : o.model_name;
    const std::string identifier = matlab_name(name);

    // Set the configuration up, keeping every file it reads.
    auto files = std::make_shared<BundleFiles>(root);
    SetupOptions setup = o.setup;
    setup.files = files;
    const json config = parse_json(text, o.configuration);
    const std::shared_ptr<const Model> model = build_model(config, "", setup);
    const Simulation start(model);

    // The variables: inputs and parameters (stored), then outputs.
    std::vector<FmuVariable> variables;
    std::set<std::string> taken;
    auto describe = [&](const std::string& n) {
        const auto r = model->vars.try_resolve(n);
        return r ? model->vars[r->variable] : VariableInfo{};
    };
    for (const auto* list : {&o.inputs, &o.parameters}) {
        const bool inputs = list == &o.inputs;
        for (const std::string& n : *list) {
            try {
                (void)model->start_slot(n);
            } catch (const Error& e) {
                throw Error("'" + n + "' cannot be " + (inputs ? "an input" : "a parameter") +
                            " of the FMU: " + e.what());
            }
            if (!taken.insert(n).second) {
                throw Error("'" + n + "' is named twice among the FMU's variables");
            }
            const VariableInfo info = describe(n);
            variables.push_back({n, inputs ? "input" : "parameter", info.unit, info.description,
                                 start.get(n), 0});
        }
    }
    std::vector<std::string> outputs = o.outputs;
    if (outputs.empty() && !model->recorders.empty()) {
        outputs = model->recorders.front().columns;
    }
    if (outputs.empty()) {
        throw Error("give the FMU's outputs: the configuration has no recorder to take them from");
    }
    const std::vector<std::string> columns = model->column_names(outputs);
    const std::vector<std::string> units = model->column_units(outputs);
    for (std::size_t c = 0; c < columns.size(); ++c) {
        if (columns[c] == "time") {
            continue; // the importer knows the time
        }
        if (!taken.insert(columns[c]).second) {
            throw Error("'" + columns[c] + "' is named twice among the FMU's variables");
        }
        variables.push_back({columns[c], "output", units[c], describe(columns[c]).description,
                             0.0, 0});
    }
    for (std::size_t i = 0; i < variables.size(); ++i) {
        variables[i].reference = static_cast<unsigned>(i + 1); // 0 is the time
    }

    // The resources: the configuration, its files and its plugins.
    std::vector<std::pair<std::string, std::string>> resources;
    json manifest = json::object();
    manifest["format_version"] = 1;
    manifest["flukt"] = {{"version", std::string(version())},
                         {"revision", std::string(git_revision())}};
    manifest["configuration"] = config;
    manifest["configuration_file"] = from_path(config_path.filename());
    json file_list = json::array();
    std::vector<std::string> packed;
    int index = 0;
    for (const auto& [key, content] : files->files()) {
        const std::string stored = "files/" + std::to_string(++index) + "_" +
                                   from_path(to_path(key).filename());
        resources.emplace_back("resources/" + stored, content);
        file_list.push_back({{"name", key}, {"resource", stored}});
        packed.push_back(key);
    }
    manifest["files"] = std::move(file_list);
    json plugin_list = json::array();
    for (const json& p : model->provenance.value("plugins", json::array())) {
        const fs::path file = to_path(p.at("file").get<std::string>());
        const std::string stored = "plugins/" + p.at("name").get<std::string>() +
                                   from_path(file.extension());
        resources.emplace_back("resources/" + stored, read_file(file, "the plugin"));
        plugin_list.push_back(stored);
    }
    manifest["plugins"] = std::move(plugin_list);
    json var_list = json::array();
    for (const FmuVariable& v : variables) {
        var_list.push_back({{"name", v.name},
                            {"valueReference", v.reference},
                            {"causality", v.causality}});
    }
    manifest["variables"] = std::move(var_list);
    const std::string manifest_text = manifest.dump(1);

    // The model description, identified by the digest of what the FMU computes with.
    std::string digest_source = manifest_text;
    for (const auto& [path, content] : resources) {
        digest_source += path + sha256_hex(content);
    }
    const std::string h = sha256_hex(digest_source);
    const std::string guid = "{" + h.substr(0, 8) + "-" + h.substr(8, 4) + "-" + h.substr(12, 4) +
                             "-" + h.substr(16, 4) + "-" + h.substr(20, 12) + "}";
    const std::string description = config.value("description", std::string("Flukt: " + name));
    const std::string model_description =
        o.fmi_version == 2
            ? description_fmi2(o, name, identifier, guid, description, variables)
            : description_fmi3(o, name, identifier, guid, description, variables);

    const auto [folder, ext] = platform(o.fmi_version);
    std::vector<std::pair<std::string, std::string>> entries;
    entries.emplace_back("modelDescription.xml", model_description);
    entries.emplace_back("binaries/" + folder + "/" + identifier + ext,
                         read_file(to_path(o.binary), "Flukt's FMU library"));
    entries.emplace_back("resources/flukt_fmu.json", manifest_text);
    for (auto& r : resources) {
        entries.push_back(std::move(r));
    }
    const std::string archive = zip_archive(entries);
    const std::string out = o.output.empty() ? from_path(config_path.parent_path() / (name + ".fmu"))
                                             : o.output;
    write_binary_file(out, archive);

    FmuReport report;
    report.file = out;
    report.model_identifier = identifier;
    report.platform = folder;
    for (const FmuVariable& v : variables) {
        report.variables.push_back(v.name + " (" + v.causality + ")");
    }
    report.files = packed;
    report.bytes = archive.size();
    return report;
}

} // namespace flukt
