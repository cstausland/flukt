#include <flukt/core/error.hpp>
#include <flukt/core/units.hpp>
#include <flukt/integrators/runge_kutta.hpp>
#include <flukt/sim/model.hpp>
#include <flukt/sim/reference.hpp>
#include <flukt/version.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <string_view>
#include <vector>

namespace flukt {

namespace {

std::string_view shape_name(Shape s) noexcept {
    switch (s) {
    case Shape::scalar:
        return "scalar";
    case Shape::vec3:
        return "vector";
    case Shape::quat:
        return "quaternion";
    case Shape::mat3:
        return "matrix";
    }
    return "scalar";
}

std::string role_name(ModelRole r) {
    return std::string(to_string(r));
}

/// The groups of built-in variables, by their first name segment, in the order of the reference.
const std::vector<std::pair<std::string, std::string>>& variable_groups() {
    static const std::vector<std::pair<std::string, std::string>> groups{
        {"time", "Time and dates"},
        {"phase", "Phases"},
        {"state", "The integrated state"},
        {"motion", "Motion: accelerations and moments"},
        {"geo", "Position and velocity relative to the central body"},
        {"inertial", "Position and velocity in the inertial frame"},
        {"frame", "Frames"},
        {"body", "The body's attitude and rotation"},
        {"aero", "Air data"},
        {"orbit", "The osculating orbit"},
        {"launch", "The launch point"},
        {"vehicle", "The vehicle (setup.vehicle)"},
        {"random", "Random numbers"},
    };
    return groups;
}

/// Descriptions of the vehicle's properties, which are definitions of the configuration.
const std::map<std::string, std::pair<std::string, std::string>>& vehicle_notes() {
    static const std::map<std::string, std::pair<std::string, std::string>> notes{
        {"vehicle.mass", {"kg", "Mass; a number, a definition, or {\"initial\", \"rate\"}"}},
        {"vehicle.reference_area", {"m^2", "Aerodynamic reference area"}},
        {"vehicle.reference_length", {"m", "Aerodynamic reference length"}},
        {"vehicle.center_of_mass",
         {"m", "Centre of mass, body frame, from the vehicle's reference point"}},
        {"vehicle.inertia",
         {"kg m^2", "Inertia tensor about the centre of mass: three principal moments, or nine "
                    "elements row by row (off-diagonal elements are minus the products of "
                    "inertia)"}},
    };
    return notes;
}

/// A model with every kind of built-in variable: a round, rotating Earth with a date, an
/// atmosphere, wind and six degrees of freedom.
std::shared_ptr<const Model> representative_model() {
    return build_model(json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "epoch": "2027-01-01T00:00:00Z" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 1, "reference_area": 1, "reference_length": 1,
                         "center_of_mass": [0, 0, 0], "inertia": [1, 1, 1] },
            "initial_state": { "position": { "geodetic": { "latitude": 0, "longitude": 0,
                                                           "altitude": 1000 } } },
            "models": { "gravity": { "type": "j2" }, "atmosphere": { "type": "us1976" },
                        "wind": { "type": "ned", "components": [0, 0, 0] } }
        }
    })json"));
}

std::string cell(std::string text) {
    std::string out;
    for (char c : text) {
        if (c == '|') {
            out += "\\|";
        } else if (c == '\n') {
            out += ' ';
        } else {
            out += c;
        }
    }
    return out;
}

std::string value_text(const json& v) {
    if (v.is_null()) {
        return "";
    }
    if (v.is_string()) {
        return "`" + v.get<std::string>() + "`";
    }
    return "`" + v.dump() + "`";
}

/// The variables of a table that `keep` accepts, described, in the order of their names.
json describe_variables(const VariableTable& vars,
                        const std::function<bool(const std::string&)>& keep) {
    std::vector<int> ids;
    for (int i = 0; i < vars.count(); ++i) {
        if (keep(vars[i].name)) {
            ids.push_back(i);
        }
    }
    std::sort(ids.begin(), ids.end(), [&](int a, int b) { return vars[a].name < vars[b].name; });
    json out = json::array();
    for (int i : ids) {
        const VariableInfo& v = vars[i];
        std::string unit = v.unit, description = v.description;
        if (const auto it = vehicle_notes().find(v.name); it != vehicle_notes().end()) {
            unit = it->second.first;
            description = it->second.second;
        }
        out.push_back({{"name", v.name},
                       {"shape", shape_name(v.shape)},
                       {"origin", to_string(v.origin)},
                       {"unit", unit},
                       {"description", description}});
    }
    return out;
}

} // namespace

json variable_reference() {
    const std::shared_ptr<const Model> m = representative_model();
    std::set<std::string> prefixes;
    for (const auto& [prefix, title] : variable_groups()) {
        prefixes.insert(prefix);
    }
    return describe_variables(m->vars, [&](const std::string& name) {
        return prefixes.count(name.substr(0, name.find('.'))) != 0;
    });
}

json variable_list(const VariableTable& vars) {
    return describe_variables(vars, [](const std::string&) { return true; });
}

json type_reference(const ModelRegistry& registry) {
    const FrameSetup earth{};
    json models = json::array();
    for (const std::string& name : registry.types()) {
        const ModelType* t = registry.find(name);
        json params = json::array();
        for (const ParamSpec& p : t->parameters(earth)) {
            params.push_back({{"name", p.name},
                              {"shape", shape_name(p.shape)},
                              {"default", p.default_value},
                              {"unit", p.unit},
                              {"description", p.description}});
        }
        json options = json::array();
        json defaults = json::object();
        for (const OptionSpec& o : t->options()) {
            options.push_back({{"name", o.name},
                               {"default", o.default_value},
                               {"required", o.required},
                               {"choices", o.choices},
                               {"description", o.description}});
            defaults[o.name] = o.default_value;
        }
        json outputs = json::array();
        for (const OutputSpec& o : t->outputs()) {
            outputs.push_back({{"name", o.name},
                               {"shape", shape_name(o.shape)},
                               {"unit", o.unit},
                               {"description", o.description}});
        }
        json states = json::array();
        try {
            for (const StateSpec& s : t->states(defaults, "")) {
                states.push_back({{"name", s.name},
                                  {"rate", s.rate},
                                  {"unit", s.unit},
                                  {"description", s.description}});
            }
        } catch (const Error&) {
            // The states depend on options that have no default.
        }
        models.push_back({{"type", name},
                          {"role", role_name(t->role())},
                          {"description", t->description()},
                          {"parameters", params},
                          {"options", options},
                          {"outputs", outputs},
                          {"states", states}});
    }
    json controllers = json::array();
    for (const std::string& name : registry.controller_types()) {
        const ControllerType* t = registry.find_controller(name);
        json params = json::array();
        for (const ParamSpec& p : t->parameters()) {
            params.push_back({{"name", p.name},
                              {"shape", shape_name(p.shape)},
                              {"default", p.default_value},
                              {"unit", p.unit},
                              {"description", p.description}});
        }
        json options = json::array();
        for (const OptionSpec& o : t->options()) {
            options.push_back({{"name", o.name},
                               {"default", o.default_value},
                               {"required", o.required},
                               {"choices", o.choices},
                               {"description", o.description}});
        }
        json memory = json::array();
        for (const MemorySpec& s : t->memory()) {
            memory.push_back({{"name", s.name},
                              {"shape", shape_name(s.shape)},
                              {"initial", s.initial},
                              {"unit", s.unit},
                              {"description", s.description}});
        }
        controllers.push_back({{"type", name},
                               {"description", t->description()},
                               {"parameters", params},
                               {"options", options},
                               {"memory", memory}});
    }
    return {{"models", models}, {"controllers", controllers}, {"methods", method_names()}};
}

namespace {

/// The group of a built-in variable: the first segment of its name, such as "geo".
std::string group_of(const std::string& name) {
    return name.substr(0, name.find('.'));
}

/// A table of variables, those that `keep` accepts.
void variable_table(std::ostringstream& md, const json& vars,
                    const std::function<bool(const std::string&)>& keep) {
    md << "| Variable | Unit | Shape | Description |\n|---|---|---|---|\n";
    for (const json& v : vars) {
        const std::string name = v.at("name").get<std::string>();
        if (!keep(name)) {
            continue;
        }
        md << "| `" << name << "` | " << cell(v.at("unit").get<std::string>()) << " | "
           << v.at("shape").get<std::string>() << " | "
           << cell(v.at("description").get<std::string>()) << " |\n";
    }
}

/// A model type: its heading, description, parameters, options, outputs and states.
void model_type_section(std::ostringstream& md, const json& t, const std::string& heading) {
    md << heading << "\n\n" << t.at("description").get<std::string>() << "\n\n";
    if (!t.at("parameters").empty()) {
        md << "| Parameter | Shape | Default | Unit | Description "
              "|\n|---|---|---|---|---|\n";
        for (const json& p : t.at("parameters")) {
            md << "| `" << p.at("name").get<std::string>() << "` | "
               << p.at("shape").get<std::string>() << " | "
               << (p.at("default").is_null() ? std::string("none")
                                             : cell(value_text(p.at("default"))))
               << " | " << cell(p.at("unit").get<std::string>()) << " | "
               << cell(p.at("description").get<std::string>()) << " |\n";
        }
        md << "\n";
    }
    if (!t.at("options").empty()) {
        md << "| Option | Default | Choices | Description |\n|---|---|---|---|\n";
        for (const json& o : t.at("options")) {
            std::string choices;
            for (const json& c : o.at("choices")) {
                choices += (choices.empty() ? "" : ", ") + value_text(c);
            }
            md << "| `" << o.at("name").get<std::string>() << "` | "
               << (o.at("required").get<bool>() ? std::string("required")
                                                : cell(value_text(o.at("default"))))
               << " | " << choices << " | " << cell(o.at("description").get<std::string>())
               << " |\n";
        }
        md << "\n";
    }
    if (!t.at("outputs").empty()) {
        md << "| Output | Shape | Unit | Description |\n|---|---|---|---|\n";
        for (const json& o : t.at("outputs")) {
            md << "| `" << o.at("name").get<std::string>() << "` | "
               << o.at("shape").get<std::string>() << " | "
               << cell(o.at("unit").get<std::string>()) << " | "
               << cell(o.at("description").get<std::string>()) << " |\n";
        }
        md << "\n";
    }
    if (!t.at("states").empty()) {
        md << "| State | Rate | Unit | Description |\n|---|---|---|---|\n";
        for (const json& s : t.at("states")) {
            md << "| `" << s.at("name").get<std::string>() << "` | `"
               << s.at("rate").get<std::string>() << "` | "
               << cell(s.at("unit").get<std::string>()) << " | "
               << cell(s.at("description").get<std::string>()) << " |\n";
        }
        md << "\n";
    }
}

/// A controller type: its heading, description, parameters, options and memory.
void controller_type_section(std::ostringstream& md, const json& t, const std::string& heading) {
    md << heading << "\n\n" << t.at("description").get<std::string>() << "\n\n";
    if (!t.at("parameters").empty()) {
        md << "| Parameter | Default | Unit | Description |\n|---|---|---|---|\n";
        for (const json& p : t.at("parameters")) {
            md << "| `" << p.at("name").get<std::string>() << "` | "
               << (p.at("default").is_null() ? std::string("none")
                                             : cell(value_text(p.at("default"))))
               << " | " << cell(p.at("unit").get<std::string>()) << " | "
               << cell(p.at("description").get<std::string>()) << " |\n";
        }
        md << "\n";
    }
    if (!t.at("options").empty()) {
        md << "| Option | Default | Description |\n|---|---|---|\n";
        for (const json& o : t.at("options")) {
            md << "| `" << o.at("name").get<std::string>() << "` | "
               << (o.at("required").get<bool>() ? std::string("required")
                                                : cell(value_text(o.at("default"))))
               << " | " << cell(o.at("description").get<std::string>()) << " |\n";
        }
        md << "\n";
    }
    if (!t.at("memory").empty()) {
        md << "| Memory | Shape | Initial | Unit | Description |\n|---|---|---|---|---|\n";
        for (const json& s : t.at("memory")) {
            md << "| `" << s.at("name").get<std::string>() << "` | "
               << s.at("shape").get<std::string>() << " | `"
               << (s.at("initial").is_number() && std::isnan(s.at("initial").get<double>())
                       ? std::string("NaN")
                       : s.at("initial").dump())
               << "` | " << cell(s.at("unit").get<std::string>()) << " | "
               << cell(s.at("description").get<std::string>()) << " |\n";
        }
        md << "\n";
    }
}

void methods_section(std::ostringstream& md, const json& methods) {
    md << "## Integration methods\n\n";
    for (const json& m : methods) {
        md << "- `" << m.get<std::string>() << "`\n";
    }
    md << "\nSee `orbits.md` for their orders and costs.\n";
}

/// A unit symbol in SI units, as the reference writes it: "0.3048 m", "x 1 + 273.15 K".
std::string in_si_units(const UnitSymbol& u) {
    Unit unit;
    unit.dimension = u.dimension;
    const std::string si = si_unit(unit);
    std::ostringstream value;
    value.precision(12);
    value << u.scale;
    std::string in_si = value.str() + (si.empty() ? "" : " " + si);
    if (u.offset != 0.0) {
        std::ostringstream offset;
        offset.precision(12);
        offset << u.offset;
        in_si = "x " + value.str() + " + " + offset.str() + " " + si;
    }
    return in_si;
}

void units_section(std::ostringstream& md) {
    md << "## Units\n\n"
          "A number in a configuration can be given with its unit, as {\"value\": 35000, "
          "\"unit\": \"ft\"}, wherever its unit is known (`units.md`). Units are written with "
          "these symbols, SI prefixes where the table says so (G, M, k, h, c, m, u or \xC2\xB5, n, "
          "p, f: `km`, `ms`, `kN`, `hPa`), powers (`m^2`, `s^-1`, `m\xC2\xB2`), products (`N m`, "
          "`kg*m^2`) and quotients (`m/s`, `kg m^2/s`: everything after a `/` divides).\n\n"
          "| Symbol | Name | In SI units | Prefixes |\n|---|---|---|---|\n";
    for (const UnitSymbol& u : unit_symbols()) {
        md << "| `" << u.symbol << "` | " << u.name << " | " << cell(in_si_units(u)) << " | "
           << (u.prefixes ? "yes" : "") << " |\n";
    }
}

/// The first sentence of a description.
std::string first_sentence(const std::string& text) {
    const std::size_t end = text.find(". ");
    return end == std::string::npos ? text : text.substr(0, end + 1);
}

std::string lower(std::string text) {
    for (char& c : text) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
        }
    }
    return text;
}

const json* named(const json& list, const std::string& key, const std::string& name) {
    for (const json& item : list) {
        if (item.at(key) == name) {
            return &item;
        }
    }
    return nullptr;
}

} // namespace

std::string reference_markdown(const ModelRegistry& registry) {
    std::ostringstream md;
    md << "# Reference\n\n"
          "The built-in variables, model types, controller types and integration methods of "
          "Flukt "
       << version()
       << ". This page is generated by `flukt reference` from the code; do not edit it. The "
          "guides in this folder explain how they are used.\n\n"
          "Units are SI and radians. Shapes: a scalar is one number; a vector three (x, y, z, "
          "named as `name.x` and so on); a quaternion four (w, x, y, z); a matrix nine, row by "
          "row (`name.xx`, `name.xy`, ...). Origin: computed by the simulation, defined in the "
          "configuration, or stored (integrated or assigned). A parameter whose default is "
          "\"none\" must be set where it is used, unless its description says what happens "
          "without it.\n\n";
    std::string groups;
    const auto reserved = reserved_name_groups();
    for (std::size_t i = 0; i < reserved.size(); ++i) {
        groups += (i == 0                     ? ""
                   : i + 1 == reserved.size() ? " and "
                                              : ", ") +
                  std::string("`") + std::string(reserved[i]) + "`";
    }
    md << "Reserved names: " << groups
       << ". The built-in variables, and the outputs of the world's models, are in these groups; "
          "`flukt` is kept for groups to come. A configuration cannot define a variable in them "
          "(such as `geo.x`), nor give a model or controller one of these names. Every 1.x "
          "version of Flukt adds built-in variables only to these groups, so other names stay "
          "free for configurations.\n\n";

    md << "## Built-in variables\n\n";
    const json vars = variable_reference();
    for (const auto& [prefix, title] : variable_groups()) {
        md << "### " << title << "\n\n";
        const std::string& group = prefix; // a structured binding cannot be captured (Clang 14)
        variable_table(md, vars, [&](const std::string& name) { return group_of(name) == group; });
        md << "\n";
    }

    const json types = type_reference(registry);
    md << "## Model types\n\n"
          "A model under `models` names its type. Its parameters become the variables "
          "`<model>.<parameter>`: numbers, expressions, tables, Lua functions or callbacks, which "
          "phases can redefine. Its options are fixed choices. Its outputs are the variables "
          "`<model>.<output>`. Defaults that depend on the central body are shown for the Earth. "
          "Models with the roles gravity, atmosphere, wind and magnetic must have those names.\n\n";
    const std::vector<std::pair<std::string, std::string>> roles{
        {"gravity", "Gravity"},          {"perturbation", "Perturbing accelerations"},
        {"atmosphere", "Atmospheres"},   {"wind", "Wind"},
        {"gust", "Gusts and turbulence"}, {"magnetic", "Magnetic fields"},
        {"force", "Forces and moments"}, {"other", "Other models"}};
    for (const auto& [role, title] : roles) {
        md << "### " << title << "\n\n";
        for (const json& t : types.at("models")) {
            if (t.at("role") == role) {
                model_type_section(md, t, "#### `" + t.at("type").get<std::string>() + "`");
            }
        }
    }

    md << "## Controller types\n\n"
          "A controller under `controllers` names its type (or is a Lua function or a "
          "callback) and runs at its `rate` or `period`. See `guidance_and_control.md`.\n\n";
    for (const json& t : types.at("controllers")) {
        controller_type_section(md, t, "### `" + t.at("type").get<std::string>() + "`");
    }

    methods_section(md, types.at("methods"));
    md << "\n";
    units_section(md);
    return md.str();
}

json reference_lookup(const ModelRegistry& registry, std::string_view text) {
    const std::string query(text);
    const json types = type_reference(registry);
    const json vars = variable_reference();
    json out = {{"query", query},
                {"match", "none"},
                {"model_types", json::array()},
                {"controller_types", json::array()},
                {"variables", json::array()}};
    // A model or controller type.
    if (const json* t = named(types.at("models"), "type", query)) {
        out["match"] = "model_type";
        out["model_types"].push_back(*t);
        return out;
    }
    if (const json* t = named(types.at("controllers"), "type", query)) {
        out["match"] = "controller_type";
        out["controller_types"].push_back(*t);
        return out;
    }
    // A built-in variable, or a component of one: "geo.velocity_ned.z".
    for (const json& v : vars) {
        const std::string name = v.at("name").get<std::string>();
        if (query == name || (query.starts_with(name + ".") &&
                              query.find('.', name.size() + 1) == std::string::npos)) {
            out["match"] = "variable";
            out["variables"].push_back(v);
            return out;
        }
    }
    // A group of variables: "aero", "aero." or "aero.*".
    std::string group = query;
    for (const char* end : {".*", "."}) {
        if (group.ends_with(end)) {
            group.resize(group.size() - std::string_view(end).size());
        }
    }
    for (const auto& [prefix, title] : variable_groups()) {
        if (group == prefix) {
            out["match"] = "variables";
            out["title"] = title;
            for (const json& v : vars) {
                if (group_of(v.at("name").get<std::string>()) == prefix) {
                    out["variables"].push_back(v);
                }
            }
            return out;
        }
    }
    // An output or parameter of a model named after its type: "thrust.force".
    if (const std::size_t dot = query.find('.'); dot != std::string::npos) {
        if (const json* t = named(types.at("models"), "type", query.substr(0, dot))) {
            out["match"] = "model_type";
            out["model_types"].push_back(*t);
            return out;
        }
    }
    if (query == "units") {
        out["match"] = "units";
        out["units"] = json::array();
        for (const UnitSymbol& u : unit_symbols()) {
            out["units"].push_back({{"symbol", u.symbol},
                                    {"name", u.name},
                                    {"in_si_units", in_si_units(u)},
                                    {"prefixes", u.prefixes}});
        }
        return out;
    }
    if (query == "methods") {
        out["match"] = "methods";
        out["methods"] = types.at("methods");
        return out;
    }
    // Anything else: the types and variables whose names or descriptions mention it.
    const std::string wanted = lower(query);
    auto mentions = [&](const json& item, const char* key) {
        return lower(item.at(key).get<std::string>()).find(wanted) != std::string::npos ||
               lower(item.at("description").get<std::string>()).find(wanted) != std::string::npos;
    };
    if (!wanted.empty()) {
        for (const json& t : types.at("models")) {
            if (mentions(t, "type")) {
                out["model_types"].push_back(t);
            }
        }
        for (const json& t : types.at("controllers")) {
            if (mentions(t, "type")) {
                out["controller_types"].push_back(t);
            }
        }
        for (const json& v : vars) {
            if (mentions(v, "name")) {
                out["variables"].push_back(v);
            }
        }
    }
    if (!out["model_types"].empty() || !out["controller_types"].empty() ||
        !out["variables"].empty()) {
        out["match"] = "search";
        return out;
    }
    std::vector<std::string> names{"units", "methods"};
    for (const json& t : types.at("models")) {
        names.push_back(t.at("type").get<std::string>());
    }
    for (const json& t : types.at("controllers")) {
        names.push_back(t.at("type").get<std::string>());
    }
    for (const json& v : vars) {
        names.push_back(v.at("name").get<std::string>());
    }
    for (const auto& [prefix, title] : variable_groups()) {
        names.push_back(prefix);
    }
    const std::string close = closest_match(query, names);
    if (!close.empty()) {
        out["suggestion"] = close;
    }
    return out;
}

std::string reference_lookup_markdown(const ModelRegistry& registry, std::string_view query) {
    const json found = reference_lookup(registry, query);
    const std::string match = found.at("match").get<std::string>();
    std::ostringstream md;
    const json& vars = found.at("variables");
    auto all = [](const std::string&) { return true; };
    if (match == "model_type") {
        const json& t = found.at("model_types").front();
        model_type_section(md, t,
                           "## Model type `" + t.at("type").get<std::string>() + "` (role " +
                               t.at("role").get<std::string>() + ")");
        md << "Under \"models\", a model of this type has a name of your choice; its parameters "
              "and outputs are the variables `<name>.<parameter>` and `<name>.<output>`.\n";
    } else if (match == "controller_type") {
        const json& t = found.at("controller_types").front();
        controller_type_section(md, t, "## Controller type `" + t.at("type").get<std::string>() + "`");
    } else if (match == "variable") {
        const std::string name = vars.front().at("name").get<std::string>();
        md << "## Variable `" << name << "`\n\n";
        variable_table(md, vars, all);
        for (const auto& [prefix, title] : variable_groups()) {
            if (group_of(name) == prefix) {
                md << "\nOne of: " << title << " (`flukt reference " << prefix
                   << "` lists them).\n";
            }
        }
    } else if (match == "variables") {
        md << "## " << found.at("title").get<std::string>() << "\n\n";
        variable_table(md, vars, all);
    } else if (match == "units") {
        units_section(md);
    } else if (match == "methods") {
        methods_section(md, found.at("methods"));
    } else if (match == "search") {
        md << "## The reference on '" << found.at("query").get<std::string>() << "'\n\n";
        if (!found.at("model_types").empty()) {
            md << "Model types:\n\n";
            for (const json& t : found.at("model_types")) {
                md << "- `" << t.at("type").get<std::string>() << "` (" << t.at("role").get<std::string>()
                   << "): " << first_sentence(t.at("description").get<std::string>()) << "\n";
            }
            md << "\n";
        }
        if (!found.at("controller_types").empty()) {
            md << "Controller types:\n\n";
            for (const json& t : found.at("controller_types")) {
                md << "- `" << t.at("type").get<std::string>()
                   << "`: " << first_sentence(t.at("description").get<std::string>()) << "\n";
            }
            md << "\n";
        }
        if (!vars.empty()) {
            md << "Built-in variables:\n\n";
            variable_table(md, vars, all);
            md << "\n";
        }
        md << "`flukt reference <name>` shows a type in full.\n";
    }
    return md.str();
}

namespace {

/// The JSON Schema of configuration files, or with `vehicle_file` of vehicle files.
json make_schema(const ModelRegistry& registry, bool vehicle_file) {
    const json types = type_reference(registry);
    auto ref = [](const char* name) {
        return json{{"$ref", std::string("#/$defs/") + name}};
    };
    auto object_of = [](json properties, bool closed = true) {
        json o = {{"type", "object"}, {"properties", std::move(properties)}};
        if (closed) {
            o["additionalProperties"] = false;
        }
        return o;
    };

    json defs = json::object();
    defs["expression"] = {{"type", "string"},
                          {"description", "An expression of variables, such as \"2 * aero.mach\""}};
    defs["number_or_expression"] = {{"type", json::array({"number", "string"})}};
    defs["quantity"] = object_of(
        {{"value", {{"type", json::array({"number", "array"})}, {"items", {{"type", "number"}}}}},
         {"unit", {{"type", "string"}, {"description", "Such as ft, kt, deg, lbf, kg m^2"}}}});
    defs["quantity"]["required"] = {"value", "unit"};
    defs["quantity"]["description"] = "A number (or a list) with its unit, such as "
                                      "{\"value\": 35000, \"unit\": \"ft\"}";
    const json number_with_unit = {
        {"anyOf", json::array({{{"type", "number"}}, ref("quantity")})}};
    defs["table"] = object_of(
        {{"table",
          {{"description", "A CSV or JSON file, or {\"axes\", \"values\"}"},
           {"anyOf", json::array({{{"type", "string"}},
                                  object_of({{"axes", {{"type", "array"}}},
                                             {"values", {{"type", "array"}}}})})}}},
         {"inputs", {{"type", json::array({"string", "array"})}}},
         {"out_of_range",
          {{"anyOf", json::array({{{"enum", {"error", "clamp", "linear"}}},
                                  {{"type", "array"},
                                   {"items", {{"enum", {"error", "clamp", "linear"}}}}}})}}},
         {"input_scale", {{"type", json::array({"number", "array"})}}},
         {"value_scale", {{"type", "number"}}},
         {"unit", {{"type", "string"}, {"description", "The unit of the table's values"}}},
         {"input_units",
          {{"type", json::array({"string", "array"})},
           {"description", "The units of the breakpoints, one per input"}}}});
    defs["table"]["required"] = {"table", "inputs"};
    defs["lua_function"] = object_of({{"lua", {{"type", json::array({"string", "object"})}}},
                                      {"inputs", {{"type", json::array({"string", "array"})}}}});
    defs["lua_function"]["required"] = {"lua"};
    defs["callback"] = object_of({{"callback", {{"type", "string"}}},
                                  {"inputs", {{"type", json::array({"string", "array"})}}}});
    defs["callback"]["required"] = {"callback"};
    defs["scalar_definition"] = {
        {"description",
         "A number, a value with a unit, an expression, a table, a Lua function or a callback"},
        {"anyOf", json::array({{{"type", "number"}},
                               ref("quantity"),
                               ref("expression"),
                               ref("table"),
                               ref("lua_function"),
                               ref("callback")})}};
    defs["definition"] = {
        {"anyOf", json::array({ref("scalar_definition"),
                               {{"type", "array"}, {"items", ref("scalar_definition")}}})}};
    defs["stored"] = object_of(
        {{"initial", {{"description", "The starting value (a number, or a list for a vector)"}}},
         {"rate", {{"description", "Its rate of change, which makes it integrated"}}},
         {"unit", {{"type", "string"}, {"description", "Its unit"}}}});
    defs["stored"]["required"] = {"initial"};
    defs["variable"] = {
        {"anyOf", json::array({ref("definition"), ref("stored"), {{"type", "null"}}})}};
    defs["condition"] = {{"type", "string"},
                         {"description", "A condition such as \"geo.altitude < 0\""}};
    {
        const json one = {{"anyOf", json::array({ref("number_or_expression"), ref("quantity")})}};
        defs["assignments"] = {
            {"type", "object"},
            {"additionalProperties",
             {{"anyOf", json::array({one, {{"type", "array"}, {"items", one}}})}}},
            {"description", "Stored variables and their new values: numbers, expressions or "
                            "values with units, or lists of them for vectors"}};
    }

    // Model types: an object with "type" and the type's parameters and options.
    json model_variants = json::array();
    json phase_model_keys = {{"type", {{"type", "string"}}}, {"active", {{"type", "boolean"}}}};
    std::vector<std::string> type_names;
    for (const json& t : types.at("models")) {
        const std::string name = t.at("type").get<std::string>();
        // A vehicle file has no models of the world.
        const json& role = t.at("role");
        if (vehicle_file && (role == "gravity" || role == "atmosphere" || role == "wind" ||
                             role == "perturbation" || role == "gust" || role == "magnetic")) {
            continue;
        }
        type_names.push_back(name);
        json props = {{"type", {{"const", name}}},
                      {"active", {{"type", "boolean"}, {"description", "false switches it off"}}}};
        for (const json& p : t.at("parameters")) {
            json d = ref("definition");
            d["description"] = p.at("description").get<std::string>() +
                               (p.at("unit").get<std::string>().empty()
                                    ? std::string()
                                    : " [" + p.at("unit").get<std::string>() + "]");
            props[p.at("name").get<std::string>()] = d;
            phase_model_keys[p.at("name").get<std::string>()] = json::object();
        }
        for (const json& o : t.at("options")) {
            json d = {{"description", o.at("description")}};
            if (!o.at("choices").empty()) {
                d["enum"] = o.at("choices");
            }
            props[o.at("name").get<std::string>()] = d;
            phase_model_keys[o.at("name").get<std::string>()] = json::object();
        }
        json variant = object_of(props);
        variant["required"] = {"type"};
        variant["description"] = t.at("description");
        defs["model_" + name] = variant;
        model_variants.push_back(ref(("model_" + name).c_str()));
    }
    defs["model"] = {{"description", "A model: \"type\" and the type's parameters and options"},
                     {"anyOf", model_variants}};
    // A change to a model that another file or setup defines: some of its settings, without
    // "type" (a model with "type" must match that type), or null to remove it.
    json change = object_of(phase_model_keys);
    change["not"] = {{"required", {"type"}}};
    defs["model_change"] = {
        {"description", "A model: \"type\" and its settings; or, for a model defined elsewhere "
                        "(an included file, setup), some of its settings, or null to remove it"},
        {"anyOf", json::array({ref("model"), change, {{"type", "null"}}})}};

    json controller_keys = {{"type", {{"type", "string"}, {"enum", json::array()}}},
                            {"lua", {{"type", json::array({"string", "object"})}}},
                            {"callback", {{"type", "string"}}},
                            {"rate", number_with_unit},
                            {"period", number_with_unit},
                            {"active", {{"type", "boolean"}}}};
    for (const json& c : types.at("controllers")) {
        controller_keys["type"]["enum"].push_back(c.at("type"));
        for (const json& p : c.at("parameters")) {
            controller_keys[p.at("name").get<std::string>()] = {
                {"description", p.at("description")}};
        }
        for (const json& o : c.at("options")) {
            controller_keys[o.at("name").get<std::string>()] = {
                {"description", o.at("description")}};
        }
    }
    defs["controller"] = {{"anyOf", json::array({{{"type", "null"}}, object_of(controller_keys)})}};

    defs["motion"] = {
        {"anyOf", json::array({{{"enum", {"3dof", "6dof", "rail", "held"}}},
                               object_of({{"type", {{"enum", {"3dof", "6dof", "rail", "held"}}}},
                                          {"attitude",
                                           {{"enum",
                                             {"air_velocity", "earth_velocity", "inertial_velocity",
                                              "launch", "command"}}}},
                                          {"pitch", ref("definition")},
                                          {"yaw", ref("definition")},
                                          {"variable_mass", {{"type", "boolean"}}}})})}};
    json tolerance = object_of({{"rtol", {{"type", "number"}}}, {"atol", {{"type", "number"}}}});
    defs["integrator"] =
        object_of({{"method", {{"enum", types.at("methods")}}},
                   {"rtol", {{"type", "number"}}},
                   {"atol", {{"type", "number"}}},
                   {"tolerances", {{"type", "object"}, {"additionalProperties", tolerance}}},
                   {"step", number_with_unit},
                   {"max_step", number_with_unit},
                   {"initial_step", number_with_unit}});
    defs["recorder"] = {
        {"anyOf", json::array({{{"type", "null"}},
                               object_of({{"variables",
                                           {{"type", "array"}, {"items", {{"type", "string"}}}}},
                                          {"every",
                                           {{"anyOf", json::array({{{"type", "number"}},
                                                                   {{"const", "step"}},
                                                                   ref("quantity")})}}},
                                          {"units",
                                           {{"type", "object"},
                                            {"additionalProperties", {{"type", "string"}}},
                                            {"description",
                                             "Units to record variables in, such as "
                                             "{\"geo.altitude\": \"ft\"}"}}},
                                          {"file",
                                           {{"type", "string"},
                                            {"pattern", "\\.([Jj][Ss][Oo][Nn]|[Cc][Ss][Vv]|[Pp][Aa][Rr][Qq][Uu][Ee][Tt]|"
                                                        "[Mm][Aa][Tt])$"},
                                            {"description",
                                             "The file to write; its extension names the "
                                             "format: .json, .csv, .parquet or .mat"}}},
                                          {"active", {{"type", "boolean"}}}})})}};
    defs["event"] = object_of(
        {{"when", ref("condition")},
         {"set", ref("assignments")},
         {"lua", {{"type", json::array({"string", "object"})}}},
         {"stop",
          {{"type", "boolean"},
           {"description", "Ends the run where the event happens, after its set and lua"}}},
         {"message",
          {{"type", "string"},
           {"description", "What the log says, instead of the event's name and condition"}}},
         {"active", {{"type", "boolean"}}}});
    const json numbers3 = {{"type", "array"}, {"items", {{"type", "number"}}}, {"minItems", 3},
                           {"maxItems", 3}};
    defs["part"] = object_of({{"mass", ref("variable")},
                              {"shape", {{"enum", {"cylinder", "hollow_cylinder", "tank"}}}},
                              {"center_of_mass", ref("variable")},
                              {"inertia", ref("variable")},
                              {"radius", number_with_unit},
                              {"length", number_with_unit},
                              {"density", number_with_unit},
                              {"position", {{"anyOf", json::array({numbers3, ref("quantity")})}}},
                              {"axis", numbers3}});
    defs["rotor"] = object_of(
        {{"axis", ref("variable")},
         {"inertia", ref("variable")},
         {"speed", ref("variable")},
         {"diameter", ref("variable")},
         {"position", ref("variable")}});
    defs["rotor"]["required"] = {"axis", "inertia", "speed"};
    json vehicle = object_of(
        {{"mass", ref("variable")},
         {"reference_area", ref("variable")},
         {"reference_length", ref("variable")},
         {"center_of_mass", ref("variable")},
         {"inertia", ref("variable")},
         {"parts",
          {{"type", "object"},
           {"additionalProperties",
            {{"anyOf", json::array({ref("part"), {{"type", "null"}}})}}}}},
         {"rotors",
          {{"type", "object"},
           {"additionalProperties",
            {{"anyOf", json::array({ref("rotor"), {{"type", "null"}}})}}}}}});
    // Every section may be null, which removes what an included file or setup gave it.
    auto nullable = [](json s) {
        return json{{"anyOf", json::array({std::move(s), {{"type", "null"}}})}};
    };
    json common = {
        {"variables", nullable({{"type", "object"}, {"additionalProperties", ref("variable")}})},
        {"vehicle", nullable(vehicle)},
        {"motion", nullable(ref("motion"))},
        {"integrator", nullable(ref("integrator"))},
        {"record", nullable({{"type", "object"}, {"additionalProperties", ref("recorder")}})},
        {"events",
         nullable({{"type", "object"}, {"additionalProperties", nullable(ref("event"))}})},
        {"controllers",
         nullable({{"type", "object"}, {"additionalProperties", ref("controller")}})},
        {"models", nullable({{"type", "object"}, {"additionalProperties", ref("model_change")}})},
        {"lua_after_step", {{"type", json::array({"string", "object", "null"})}}}};

    json until_item = {
        {"anyOf", json::array({ref("condition"), object_of({{"when", ref("condition")},
                                                            {"next", {{"type", "string"}}}})})}};
    json setup = common;
    setup["initial_state"] = object_of({{"position", {{"type", "object"}}},
                                        {"velocity", {{"type", "object"}}},
                                        {"orbit", {{"type", "object"}}},
                                        {"tle", {{"type", "array"}, {"items", {{"type", "string"}}}}},
                                        {"attitude", {{"type", "object"}}},
                                        {"angular_velocity", {{"type", "object"}}},
                                        {"launch", object_of({{"position", {{"type", "object"}}},
                                                              {"azimuth",
                                                               {{"anyOf", json::array({ref("number_or_expression"),
                                                                                       ref("quantity")})}}}})}});
    setup["initial_state"]["properties"]["launch"]["description"] =
        "The launch point and the direction downrange, for launch.* (by default the starting "
        "position and the azimuth of the starting attitude)";
    setup["trim"] = object_of({{"adjust", {{"type", "array"}, {"items", {{"type", "string"}}}}},
                               {"zero", {{"type", "array"}, {"items", {{"type", "string"}}}}},
                               {"tolerance", {{"type", "number"}}},
                               {"max_iterations", {{"type", "number"}}}});
    setup["stop"] = {{"anyOf", json::array({ref("condition"),
                                            {{"type", "array"}, {"items", ref("condition")}}})}};
    json phase = common;
    phase["name"] = {{"type", "string"}};
    phase["based_on"] = {{"type", "string"}};
    phase["until"] = {
        {"anyOf", json::array({until_item, {{"type", "array"}, {"items", until_item}}})}};
    phase["at_start"] = ref("assignments");
    phase["lua_at_start"] = {{"type", json::array({"string", "object"})}};
    phase["lua_at_end"] = {{"type", json::array({"string", "object"})}};
    json release = object_of(
        {{"name", {{"type", "string"}}},
         {"vehicle", {{"type", "string"}, {"description", "The released body's vehicle file"}}},
         {"profile", {{"type", "string"}}},
         {"position",
          {{"type", "array"},
           {"items", ref("number_or_expression")},
           {"minItems", 3},
           {"maxItems", 3},
           {"description", "Its centre of mass, body frame, from the vehicle's reference point"}}},
         {"parameters",
          {{"type", "object"}, {"additionalProperties", ref("number_or_expression")}}}});
    release["required"] = {"name"};
    phase["releases"] = {{"type", "array"},
                         {"items", release},
                         {"description", "Bodies that leave the vehicle as the phase begins"}};
    json phase_schema = object_of(phase);
    phase_schema["required"] = {"name"};

    json orientation = {
        {"anyOf", json::array({{{"enum", {"simple", "frozen", "full"}}},
                               object_of({{"mode", {{"enum", {"simple", "frozen", "full"}}}},
                                          {"interval", number_with_unit},
                                          {"data",
                                           {{"type", {"object", "string"}},
                                            {"description",
                                             "A table or constants, or a file of the IERS "
                                             "(finals2000A or EOP 20 C04)"}}},
                                          {"file",
                                           {{"type", "string"},
                                            {"description",
                                             "The Moon: JPL's orientation file, such as "
                                             "moon_pa_de440_200625.bpc"}}},
                                          {"frame",
                                           {{"enum", {"mean_earth", "principal_axes"}}}}})})}};
    json run = object_of(
        {{"epoch",
          {{"type", "string"},
           {"description",
            "ISO 8601 date and time with its scale, such as \"2027-06-01T12:00:00Z\""}}},
         {"central_body", {{"type", json::array({"string", "object"})}}},
         {"integration_frame", {{"type", "string"}}},
         {"orientation", orientation},
         {"earth_orientation", orientation},
         {"ephemerides",
          {{"type", "string"},
           {"description", "\"erfa\" (the default), or a JPL ephemeris file such as "
                           "de440s.bsp"}}},
         {"max_steps", {{"type", "number"}}},
         {"terrain",
          {{"anyOf", json::array({{{"type", "number"}}, ref("quantity"), ref("table")})},
           {"description", "The height of the ground: a number, or a table over geo.latitude "
                           "and geo.longitude (geo.north and geo.east on a flat Earth)"}}},
         {"seed",
          {{"type", "integer"},
           {"minimum", 0},
           {"description", "Seed of the random numbers (turbulence, sensors): random.seed"}}},
         {"sensitivities",
          {{"type", "object"},
           {"description", "Carry the state transition matrix along each run, and the "
                           "sensitivities to the stored variables in \"parameters\" "
                           "(analysis.md)"},
           {"properties", {{"parameters", {{"type", "array"}, {"items", {{"type", "string"}}}}}}},
           {"additionalProperties", false}}},
         {"lua",
          object_of({{"scripts", {{"type", "object"}}}, {"libraries", {{"type", "array"}}}})}});

    const json strings = {{"type", "array"}, {"items", {{"type", "string"}}}};
    const json modes = {
        {"description", "Modes of the vehicle file whose settings the phase applies"},
        {"anyOf", json::array({{{"type", "string"}}, strings})}};
    defs["extensions"] = {
        {"type", "object"},
        {"description", "Data for other tools, which Flukt does not read: objects named "
                        "\"owner.name\""},
        {"propertyNames", {{"pattern", "^[^.]+\\..+$"}}},
        {"additionalProperties", {{"type", "object"}}}};

    json root;
    if (vehicle_file) {
        // The settings of a vehicle: no integrator or recorders, which belong to the scenario.
        json settings = common;
        settings.erase("integrator");
        settings.erase("record");
        json vphase = settings;
        for (const char* k :
             {"name", "based_on", "until", "at_start", "lua_at_start", "lua_at_end"}) {
            vphase[k] = phase[k];
        }
        vphase["modes"] = modes;
        vphase["releases"] = phase["releases"];
        json vphase_schema = object_of(vphase);
        vphase_schema["required"] = {"name"};
        const json deviation = {{"type", "number"}};
        const json uncertainty = {
            {"description", "How far the real value may differ from \"value\""},
            {"anyOf",
             json::array({object_of({{"normal", object_of({{"sd", deviation}})}}),
                          object_of({{"truncated_normal", object_of({{"sd", deviation},
                                                                     {"min", deviation},
                                                                     {"max", deviation}})}}),
                          object_of({{"uniform", object_of({{"min", deviation},
                                                            {"max", deviation}})}})})}};
        const json parameter = object_of(
            {{"value", {{"type", "number"}, {"description", "The default"}}},
             {"unit", {{"type", "string"}}},
             {"range",
              {{"type", "array"},
               {"minItems", 2},
               {"maxItems", 2},
               {"items", {{"type", json::array({"number", "null"})}}},
               {"description", "[min, max] where the vehicle is valid; null for no limit"}}},
             {"description", {{"type", "string"}}},
             {"uncertainty", uncertainty}});
        const json input = object_of({{"unit", {{"type", "string"}}},
                                      {"description", {{"type", "string"}}},
                                      {"default", ref("variable")}});
        json profile = object_of({{"description", {{"type", "string"}}},
                                  {"phases", {{"type", "array"}, {"items", vphase_schema}}}});
        profile["required"] = {"phases"};
        root = object_of(
            {{"$schema", {{"type", "string"}}},
             {"format_version", {{"const", 1}}},
             {"kind", {{"const", "vehicle"}}},
             {"name", {{"type", "string"}}},
             {"version", {{"type", "string"}}},
             {"description", {{"type", "string"}}},
             {"authors", strings},
             {"license", {{"type", "string"}}},
             {"sources", strings},
             {"fidelity", {{"type", "string"}}},
             {"keywords", strings},
             {"include", strings},
             {"lua", object_of({{"scripts", {{"type", "object"}}}})},
             {"parameters", {{"type", "object"}, {"additionalProperties", parameter}}},
             {"inputs", {{"type", "object"}, {"additionalProperties", input}}},
             {"outputs", {{"type", "object"}, {"additionalProperties", {{"type", "string"}}}}},
             {"setup", object_of(settings)},
             {"modes", {{"type", "object"}, {"additionalProperties", object_of(settings)}}},
             {"profiles", {{"type", "object"}, {"additionalProperties", profile}}},
             {"default_profile", {{"type", "string"}}},
             {"envelope",
              {{"type", "object"},
               {"description", "Where the vehicle's data are valid: variables and their limits"},
               {"additionalProperties",
                object_of({{"min", {{"type", "number"}}}, {"max", {{"type", "number"}}}})}}},
             {"checks",
              {{"type", "array"},
               {"items",
                object_of({{"name", {{"type", "string"}}},
                           {"description", {{"type", "string"}}},
                           {"scenario", {{"type", "string"}}},
                           {"recorder", {{"type", "string"}}},
                           {"reference", {{"type", "string"}}},
                           {"tolerances",
                            {{"type", "object"},
                             {"additionalProperties",
                              object_of({{"atol", {{"type", "number"}}},
                                         {"rtol", {{"type", "number"}}}})}}}})}}},
             {"extensions", ref("extensions")},
             {"plugins",
              {{"type", "array"},
               {"items", {{"type", "string"}}},
               {"description", "The plugins whose types this file uses (plugins.md)"}}}});
        root["required"] = {"format_version", "kind", "name"};
        root["title"] = "Flukt vehicle file";
        root["description"] =
            std::string("Vehicle files of Flukt ") + std::string(version()) +
            ". Generated by `flukt schema --vehicle`; Flukt's own checks remain the authority.";
    } else {
        phase["modes"] = modes;
        phase_schema = object_of(phase);
        phase_schema["required"] = {"name"};
        // A change to a phase of the vehicle's profile: the phase's keys, without its name.
        json phase_change = phase;
        phase_change.erase("name");
        const json vehicle_ref = object_of(
            {{"file", {{"type", "string"}, {"description", "The vehicle file"}}},
             {"profile",
              {{"type", json::array({"string", "null"})},
               {"description", "The profile to fly; null removes one that an included file gives"}}},
             {"parameters", {{"type", "object"}, {"additionalProperties", number_with_unit}}},
             {"inputs", {{"type", "object"}, {"additionalProperties", ref("variable")}}},
             {"changes", object_of(common)},
             {"outside_envelope", {{"enum", {"warn", "stop"}}}}});
        root = object_of(
            {{"$schema", {{"type", "string"}}},
             {"format_version", {{"const", 1}}},
             {"kind",
              {{"const", "configuration"},
               {"description", "Optional: says that this is a configuration, not a vehicle or "
                               "group file"}}},
             {"description", {{"type", "string"}}},
             {"include", strings},
             {"vehicle",
              {{"description", "The vehicle file this configuration flies"},
               {"anyOf", json::array({{{"type", "string"}}, vehicle_ref})}}},
             {"run", run},
             {"setup", object_of(setup)},
             {"phases",
              {{"anyOf", json::array({{{"type", "array"}, {"items", phase_schema}},
                                      {{"type", "object"},
                                       {"description",
                                        "Changes to the phases of the vehicle's profile, by name"},
                                       {"additionalProperties", object_of(phase_change)}}})}}},
             {"monte_carlo", {{"type", "object"}}},
             {"extensions", ref("extensions")},
             {"plugins",
              {{"type", "array"},
               {"items", {{"type", "string"}}},
               {"description", "The plugins whose types this file uses (plugins.md)"}}}});
        root["required"] = {"format_version"};
        root["title"] = "Flukt configuration";
        root["description"] =
            std::string("Configuration files of Flukt ") + std::string(version()) +
            ". Generated by `flukt schema`; Flukt's own checks remain the authority.";
    }
    root["$schema"] = "https://json-schema.org/draft/2020-12/schema";
    // "$schema" inside "properties" names the key a file may use to point at this schema.
    root["$defs"] = defs;
    return root;
}

} // namespace

json configuration_schema(const ModelRegistry& registry) {
    return make_schema(registry, false);
}

json vehicle_schema(const ModelRegistry& registry) {
    return make_schema(registry, true);
}

json group_schema() {
    auto object_of = [](json properties) {
        return json{{"type", "object"},
                    {"properties", std::move(properties)},
                    {"additionalProperties", false}};
    };
    json defs = json::object();
    defs["quantity"] = object_of(
        {{"value", {{"type", "number"}}},
         {"unit", {{"type", "string"}, {"description", "Such as s, min, h"}}}});
    defs["quantity"]["required"] = {"value", "unit"};
    const json seconds = {{"anyOf", json::array({{{"type", "number"}, {"exclusiveMinimum", 0}},
                                                 {{"$ref", "#/$defs/quantity"}}})}};
    const json name_pattern = {{"pattern", "^[A-Za-z_][A-Za-z0-9_]*$"}};
    json member = object_of(
        {{"configuration",
          {{"description", "The member's configuration file, or the configuration itself"},
           {"type", json::array({"string", "object"})}}},
         {"changes",
          {{"type", "object"},
           {"description", "Changes to the member's configuration, merged onto it"}}},
         {"joins",
          object_of(
              {{"from", {{"type", "string"}, {"description", "The member that releases it"}}},
               {"release", {{"type", "string"}, {"description", "The release's name"}}},
               {"when", {{"type", "string"}, {"description", "A condition in group variables"}}},
               {"set",
                {{"type", "object"},
                 {"description", "Start values of its stored variables: expressions in "
                                 "group variables"},
                 {"additionalProperties", {{"type", json::array({"string", "number"})}}}}}})}});
    member["required"] = {"configuration"};
    const json amount = {{"anyOf", json::array({{{"type", "number"}}, {{"$ref", "#/$defs/quantity"}}})}};
    const json at_least_zero = {
        {"anyOf", json::array({{{"type", "number"}, {"minimum", 0}}, {{"$ref", "#/$defs/quantity"}}})}};
    const json definition = {
        {"anyOf", json::array({{{"type", "number"}, {"minimum", 0}},
                               {{"$ref", "#/$defs/quantity"}},
                               {{"type", "string"},
                                {"description", "An expression in group variables, such as the "
                                                "sensor's own true_range"}}})}};
    auto described = [](json schema, const char* text) {
        schema["description"] = text;
        return schema;
    };
    json link = object_of(
        {{"from",
          {{"type", "string"},
           {"description", "The group variable whose value is passed on: \"member.variable\", "
                           "\"pair.output\" or \"sensor.output\""}}},
         {"coupling",
          {{"enum", {"hold", "continuous"}},
           {"description", "hold (default): passed on at each exchange and held until the next; "
                           "continuous: at every moment"}}},
         {"latency",
          described(at_least_zero, "Seconds from the value's moment to its delivery (hold only)")},
         {"dropouts",
          {{"type", "number"},
           {"minimum", 0},
           {"maximum", 1},
           {"description", "The fraction of values that never arrive (hold only)"}}},
         {"message",
          {{"type", "string"},
           {"pattern", "^[A-Za-z_][A-Za-z0-9_]*$"},
           {"description", "Links of one message arrive, or are lost, together: from the same "
                           "sensor (or all at exchanges), with the same latency and dropouts"}}}});
    link["required"] = {"from"};
    json pair = object_of(
        {{"from", {{"type", "string"}, {"description", "The observer, a member"}}},
         {"to", {{"type", "string"}, {"description", "The target, a member"}}},
         {"frame",
          {{"enum", {"inertial", "fixed", "lvlh", "body"}},
           {"description", "The frame of the outputs, centred on the observer; default inertial"}}}});
    pair["required"] = {"from", "to"};
    json site = object_of(
        {{"latitude", described(amount, "Geodetic latitude (round central body), rad unless given")},
         {"longitude", described(amount, "Longitude (round central body), rad unless given")},
         {"altitude", described(amount, "Height above the ellipsoid or the flat Earth, m")},
         {"north", described(amount, "From the origin of a flat Earth, m")},
         {"east", described(amount, "From the origin of a flat Earth, m")}});
    const json direction = {{"type", "array"}, {"items", {{"type", "number"}}}, {"minItems", 3},
                            {"maxItems", 3}};
    json sensor = object_of(
        {{"type",
          {{"const", "radar"}, {"description", "A sensor of range and direction (default)"}}},
         {"on", {{"type", "string"}, {"description", "The site or the member it is on"}}},
         {"observes", {{"type", "string"}, {"description", "The member it observes"}}},
         {"rate", described(amount, "Measurements per second")},
         {"period", described(seconds, "Seconds between measurements")},
         {"frame",
          {{"enum", {"local", "fixed", "inertial", "body", "lvlh"}},
           {"description", "The axes of its outputs: a site's sensor local (default) or fixed; a "
                           "member's sensor body (default), local, lvlh, inertial or fixed"}}},
         {"position",
          {{"description", "Where it is on the member, body frame, m"},
           {"anyOf", json::array({direction, object_of({{"value", direction},
                                                        {"unit", {{"type", "string"}}}})})}}},
         {"boresight", described(direction, "The direction it looks along, in its frame")},
         {"field_of_view",
          described(at_least_zero, "Half-angle about the boresight, rad unless given")},
         {"min_range", described(at_least_zero, "m")},
         {"max_range", described(at_least_zero, "m")},
         {"elevation_mask", described(amount, "The lowest elevation it sees, rad unless given")},
         {"range_noise", described(definition, "Standard deviation of the range's noise, m")},
         {"azimuth_noise", described(definition, "Standard deviation of the azimuth's noise, rad")},
         {"elevation_noise",
          described(definition, "Standard deviation of the elevation's noise, rad")},
         {"range_rate_noise",
          described(definition, "Standard deviation of the range rate's noise, m/s; without it "
                                "the range rate is not measured")},
         {"range_bias", described(amount, "m")},
         {"azimuth_bias", described(amount, "rad")},
         {"elevation_bias", described(amount, "rad")},
         {"range_rate_bias", described(amount, "m/s")},
         {"range_resolution", described(at_least_zero, "The step of the range it reports, m")},
         {"angle_resolution", described(at_least_zero, "The step of the angles it reports, rad")},
         {"detection_probability",
          described(definition,
                    "The probability of detecting a visible target at a measurement")}});
    sensor["required"] = {"on", "observes"};
    json recorder = object_of(
        {{"variables", {{"type", "array"}, {"items", {{"type", "string"}}}, {"minItems", 1}}},
         {"every",
          {{"description", "Seconds between rows (default: at every exchange)"},
           {"anyOf", seconds.at("anyOf")}}},
         {"file",
          {{"type", "string"}, {"pattern", "\\.(json|csv|parquet|mat)$"}}},
         {"units", {{"type", "object"}, {"additionalProperties", {{"type", "string"}}}}}});
    recorder["required"] = {"variables"};
    json exchange = object_of({{"every", seconds}});
    exchange["required"] = {"every"};
    json event = object_of(
        {{"when", {{"type", "string"}, {"description", "A condition in group variables"}}},
         {"stop", {{"type", "boolean"}, {"description", "Ends the group"}}},
         {"set",
          {{"type", "object"},
           {"description", "Members' stored variables to assign, by \"member.variable\""}}},
         {"message", {{"type", "string"}}}});
    event["required"] = {"when"};
    json controller = object_of(
        {{"callback", {{"type", "string"}, {"description", "A controller of the host program"}}},
         {"rate", {{"type", "number"}, {"exclusiveMinimum", 0}}},
         {"period", seconds}});
    controller["required"] = {"callback"};
    json root = object_of(
        {{"$schema", {{"type", "string"}}},
         {"format_version", {{"const", 1}}},
         {"kind", {{"const", "group"}}},
         {"description", {{"type", "string"}}},
         {"members",
          {{"type", "object"},
           {"minProperties", 1},
           {"propertyNames", name_pattern},
           {"additionalProperties", member}}},
         {"exchange", exchange},
         {"links",
          {{"type", "object"},
           {"description", "Values passed to members' stored variables, by \"member.variable\""},
           {"additionalProperties",
            {{"anyOf", json::array({{{"type", "string"}}, link})}}}}},
         {"relative",
          {{"type", "object"},
           {"propertyNames", name_pattern},
           {"additionalProperties", pair}}},
         {"events",
          {{"type", "object"}, {"propertyNames", name_pattern}, {"additionalProperties", event}}},
         {"controllers",
          {{"type", "object"},
           {"propertyNames", name_pattern},
           {"additionalProperties", controller}}},
         {"sites",
          {{"type", "object"},
           {"description", "Fixed points on the central body, where sensors may stand"},
           {"propertyNames", name_pattern},
           {"additionalProperties", site}}},
         {"sensors",
          {{"type", "object"},
           {"description", "Sensors on sites or members observing members; their outputs are "
                           "group variables"},
           {"propertyNames", name_pattern},
           {"additionalProperties", sensor}}},
         {"seed",
          {{"type", "integer"},
           {"minimum", 0},
           {"description", "The seed of the group's own random numbers: sensors' noise, links' "
                           "dropouts (default 1)"}}},
         {"threads",
          {{"type", "integer"},
           {"minimum", 1},
           {"description", "Threads for members that read no other continuously"}}},
         {"stop", {{"type", "string"}, {"description", "A condition in group variables"}}},
         {"monte_carlo",
          {{"type", "object"},
           {"description", "A Monte Carlo study of the group: dispersions of members' stored "
                           "variables, outputs of group variables"}}},
         {"record",
          {{"type", "object"}, {"propertyNames", name_pattern}, {"additionalProperties", recorder}}},
         {"extensions",
          {{"type", "object"},
           {"description", "Data for other tools, which Flukt does not read: objects named "
                           "\"owner.name\""},
           {"propertyNames", {{"pattern", "^[^.]+\\..+$"}}},
           {"additionalProperties", {{"type", "object"}}}}}});
    root["required"] = {"format_version", "kind", "members", "exchange"};
    root["title"] = "Flukt group file";
    root["description"] = std::string("Group files of Flukt ") + std::string(version()) +
                          ". Generated by `flukt schema --group`; Flukt's own checks remain the "
                          "authority.";
    root["$schema"] = "https://json-schema.org/draft/2020-12/schema";
    root["$defs"] = defs;
    return root;
}

} // namespace flukt
