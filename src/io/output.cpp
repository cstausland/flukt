#include <flukt/core/error.hpp>
#include <flukt/io/output.hpp>
#include <flukt/sim/batch.hpp>
#include <flukt/sim/group.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/version.hpp>

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>

namespace flukt {

namespace fs = std::filesystem;

namespace {

fs::path to_path(const std::string& s) {
    return fs::path(std::u8string(s.begin(), s.end()));
}

std::string from_path(const fs::path& p) {
    const std::u8string u = p.generic_u8string();
    return std::string(u.begin(), u.end());
}

void write_file(const fs::path& path, std::string_view content) {
    std::error_code ec;
    if (path.has_parent_path()) {
        fs::create_directories(path.parent_path(), ec);
    }
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        throw Error("cannot write the file '" + from_path(path) + "'");
    }
    out << content;
    if (!out) {
        throw Error("cannot write the file '" + from_path(path) + "'");
    }
}

const char* status_text(const RunStatus& s) {
    return s.running() ? "running" : (s.finished() ? "finished" : "failed");
}

} // namespace

std::vector<std::string> provenance_comments(const json& provenance) {
    std::vector<std::string> out;
    if (!provenance.is_object()) {
        return out;
    }
    if (provenance.contains("configuration_sha256")) {
        out.push_back("configuration sha256 " +
                      provenance.at("configuration_sha256").get<std::string>());
    }
    if (provenance.contains("vehicle") && provenance.at("vehicle").is_object()) {
        const json& v = provenance.at("vehicle");
        std::string line = "vehicle " + v.value("name", std::string());
        if (v.contains("version")) {
            line += " " + v.at("version").get<std::string>();
        }
        if (v.contains("profile") && v.at("profile").is_string()) {
            line += ", profile " + v.at("profile").get<std::string>();
        }
        line += ", file " + v.value("file", std::string()) + ", sha256 " +
                v.value("sha256", std::string());
        out.push_back(line);
        const json parameters = v.value("parameters", json::object());
        if (!parameters.empty()) {
            std::string values = "vehicle parameters";
            bool first = true;
            for (const auto& [name, value] : parameters.items()) {
                values += (first ? " " : ", ") + name + " " + value.dump();
                first = false;
            }
            out.push_back(values);
        }
    }
    for (const json& p : provenance.value("plugins", json::array())) {
        out.push_back("plugin " + p.value("name", std::string()) + " " +
                      p.value("version", std::string()) + ", file " +
                      p.value("file", std::string()) + ", sha256 " +
                      p.value("sha256", std::string()));
    }
    for (const json& f : provenance.value("files", json::array())) {
        std::string line = "file " + f.value("file", std::string()) + ": " +
                           std::to_string(f.value("bytes", std::size_t{0})) + " bytes, sha256 " +
                           f.value("sha256", std::string());
        for (const auto& [key, value] : f.items()) {
            if (key == "file" || key == "bytes" || key == "sha256") {
                continue;
            }
            std::string k = key;
            std::replace(k.begin(), k.end(), '_', ' ');
            line += ", " + k + " " + (value.is_string() ? value.get<std::string>() : value.dump());
        }
        out.push_back(line);
    }
    return out;
}

json output_document(json content, const json& provenance) {
    content["format_version"] = 1;
    content["software"] = {{"name", "Flukt"},
                           {"version", std::string(version())},
                           {"revision", std::string(git_revision())}};
    if (provenance.is_object()) {
        json p = provenance;
        p.erase("software"); // given by itself, as in results
        content["provenance"] = std::move(p);
    }
    return content;
}

void append_number(std::string& out, double v) {
    char buffer[32];
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
    const auto result = std::to_chars(buffer, buffer + sizeof buffer, v);
    out.append(buffer, result.ptr);
#else
    const int n = std::snprintf(buffer, sizeof buffer, "%.17g", v);
    out.append(buffer, static_cast<std::size_t>(n));
#endif
}

void write_text_file(const std::string& path, const std::string& content) {
    write_file(to_path(path), content);
}

void write_binary_file(const std::string& path, std::string_view content) {
    write_file(to_path(path), content);
}

ResultTable batch_table(const std::vector<BatchResult>& results, const Model& model,
                        const std::vector<std::string>& outputs,
                        const std::vector<std::pair<std::string, std::vector<double>>>& extra_columns,
                        const std::vector<std::string>& notes) {
    return batch_table(results, model.column_names(outputs), model.column_units(outputs),
                       model.provenance, extra_columns, notes);
}

ResultTable batch_table(const std::vector<BatchResult>& results,
                        const std::vector<std::string>& names, const std::vector<std::string>& units,
                        const json& provenance,
                        const std::vector<std::pair<std::string, std::vector<double>>>& extra_columns,
                        const std::vector<std::string>& notes) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    ResultTable t;
    t.name = "runs";
    t.notes = notes;
    t.provenance = provenance;
    ResultColumn run{.name = "run", .kind = ResultColumn::Kind::integer};
    ResultColumn status{.name = "status", .kind = ResultColumn::Kind::text};
    ResultColumn end_time{.name = "end_time", .unit = "s"};
    ResultColumn message{.name = "message", .kind = ResultColumn::Kind::text};
    std::vector<ResultColumn> extra(extra_columns.size());
    std::vector<ResultColumn> output(names.size());
    for (std::size_t i = 0; i < results.size(); ++i) {
        const BatchResult& r = results[i];
        run.numbers.push_back(static_cast<double>(i));
        status.texts.emplace_back(status_text(r.status));
        end_time.numbers.push_back(r.end_time);
        for (std::size_t k = 0; k < extra_columns.size(); ++k) {
            const std::vector<double>& values = extra_columns[k].second;
            extra[k].numbers.push_back(i < values.size() ? values[i] : nan);
        }
        for (std::size_t c = 0; c < names.size(); ++c) {
            // A run that failed during setup has no outputs.
            output[c].numbers.push_back(c < r.outputs.size() ? r.outputs[c] : nan);
        }
        message.texts.push_back(r.status.message);
    }
    t.columns = {std::move(run), std::move(status), std::move(end_time)};
    for (std::size_t k = 0; k < extra_columns.size(); ++k) {
        extra[k].name = extra_columns[k].first;
        t.columns.push_back(std::move(extra[k]));
    }
    for (std::size_t c = 0; c < names.size(); ++c) {
        output[c].name = names[c];
        output[c].unit = units[c];
        t.columns.push_back(std::move(output[c]));
    }
    t.columns.push_back(std::move(message));
    return t;
}

ResultTable batch_events_table(const std::vector<BatchResult>& results, const Model& model,
                               const std::vector<std::string>& event_outputs,
                               const std::vector<std::string>& notes) {
    return batch_events_table(results, model.column_names(event_outputs),
                              model.column_units(event_outputs), model.provenance, notes);
}

ResultTable batch_events_table(const std::vector<BatchResult>& results,
                               const std::vector<std::string>& names,
                               const std::vector<std::string>& units, const json& provenance,
                               const std::vector<std::string>& notes) {
    ResultTable t;
    t.name = "events";
    t.notes = notes;
    t.provenance = provenance;
    ResultColumn run{.name = "run", .kind = ResultColumn::Kind::integer};
    ResultColumn time{.name = "time", .unit = "s"};
    ResultColumn phase{.name = "phase", .kind = ResultColumn::Kind::text};
    ResultColumn event{.name = "event", .kind = ResultColumn::Kind::text};
    std::vector<ResultColumn> output(names.size());
    for (std::size_t i = 0; i < results.size(); ++i) {
        for (const LogEntry& e : results[i].events) {
            run.numbers.push_back(static_cast<double>(i));
            time.numbers.push_back(e.time);
            phase.texts.push_back(e.phase);
            event.texts.push_back(e.text);
            for (std::size_t c = 0; c < names.size(); ++c) {
                output[c].numbers.push_back(c < e.values.size()
                                                ? e.values[c]
                                                : std::numeric_limits<double>::quiet_NaN());
            }
        }
    }
    t.columns = {std::move(run), std::move(time), std::move(phase), std::move(event)};
    for (std::size_t c = 0; c < names.size(); ++c) {
        output[c].name = names[c];
        output[c].unit = units[c];
        t.columns.push_back(std::move(output[c]));
    }
    return t;
}

std::vector<std::string> write_outputs(const Simulation& sim, const std::string& folder,
                                       const std::string& resolved_name, bool all_recorders,
                                       FileFormat format) {
    const fs::path base = to_path(folder.empty() ? std::string(".") : folder);
    std::vector<std::string> written;
    for (const RecorderSpec& r : sim.model().recorders) {
        if (r.file.empty() && !all_recorders) {
            continue;
        }
        const std::string file =
            r.file.empty() ? r.name + std::string(format_extension(format)) : r.file;
        const fs::path path = base / to_path(file);
        write_file(path, encode(recording_table(sim, r.name), format_of(file)));
        written.push_back(from_path(path));
    }
    if (!resolved_name.empty()) {
        const fs::path path = base / to_path(resolved_name);
        write_file(path, sim.resolved_config().dump(2) + "\n");
        written.push_back(from_path(path));
    }
    // "<name>.<what>.json" next to "<name>.resolved.json".
    auto beside = [&](const std::string& what) {
        const std::string suffix = ".resolved.json";
        if (resolved_name.size() > suffix.size() &&
            resolved_name.compare(resolved_name.size() - suffix.size(), suffix.size(), suffix) ==
                0) {
            return resolved_name.substr(0, resolved_name.size() - suffix.size()) + "." + what +
                   ".json";
        }
        return what + ".json";
    };
    // The bodies released, if any.
    if (!sim.releases().empty()) {
        const fs::path path = base / to_path(beside("releases"));
        write_file(path, output_document({{"releases", sim.releases()}}, sim.provenance()).dump(2) +
                             "\n");
        written.push_back(from_path(path));
    }
    // The sensitivities, if the run carried them.
    if (sim.has_sensitivities()) {
        const fs::path path = base / to_path(beside("sensitivities"));
        write_file(path,
                   output_document(sim.sensitivities().to_json(), sim.provenance()).dump(2) + "\n");
        written.push_back(from_path(path));
    }
    return written;
}

std::vector<std::string> write_group_outputs(const Group& group, const std::string& folder,
                                             const std::string& resolved_name,
                                             bool all_recorders, FileFormat format) {
    const fs::path base = to_path(folder.empty() ? std::string(".") : folder);
    std::vector<std::string> written;
    for (const std::string& name : group.recorder_names()) {
        const std::string named = group.recorder_file(name);
        if (named.empty() && !all_recorders) {
            continue;
        }
        const std::string file =
            named.empty() ? name + std::string(format_extension(format)) : named;
        const fs::path path = base / to_path(file);
        write_file(path, group.recording(name, format_of(file)));
        written.push_back(from_path(path));
    }
    if (!resolved_name.empty()) {
        const fs::path path = base / to_path(resolved_name);
        write_file(path, group.resolved_config().dump(2) + "\n");
        written.push_back(from_path(path));
    }
    for (const std::string& name : group.member_names()) {
        const std::string member_folder = from_path(base / to_path(name));
        for (std::string& path : write_outputs(group.member(name), member_folder,
                                               name + ".resolved.json", all_recorders, format)) {
            written.push_back(std::move(path));
        }
    }
    return written;
}

} // namespace flukt
