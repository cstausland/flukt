// Vehicle files: reading them, checking them, and merging one into the configuration that
// flies it (docs/vehicles.md, docs/design/vehicle_files.md).

#include <flukt/core/error.hpp>
#include <flukt/core/units_json.hpp>
#include <flukt/io/files.hpp>
#include <flukt/io/sha256.hpp>
#include <flukt/io/tables.hpp>
#include <flukt/models/plugins.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/sim/vehicle.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <map>
#include <sstream>
#include <utility>

namespace flukt {

namespace {

constexpr double inf = std::numeric_limits<double>::infinity();

/// The settings a vehicle file may hold in its setup, its modes and its phases.
const std::vector<std::string>& vehicle_settings() {
    static const std::vector<std::string> keys{"variables", "vehicle",     "models",
                                               "motion",    "events",      "controllers",
                                               "lua_after_step"};
    return keys;
}

/// Settings that belong to the scenario.
const std::vector<std::string>& scenario_settings() {
    static const std::vector<std::string> keys{"integrator", "record", "stop", "initial_state",
                                               "trim"};
    return keys;
}

/// The settings a phase can have (what inherits from phase to phase).
const std::vector<std::string>& phase_settings() {
    static const std::vector<std::string> keys{"variables",  "vehicle", "models",
                                               "motion",     "integrator", "record",
                                               "events",     "controllers", "lua_after_step"};
    return keys;
}

/// The sections whose entries have names: what a vehicle defines and a scenario may not
/// redefine.
const std::vector<std::string>& named_sections() {
    static const std::vector<std::string> keys{"variables", "models", "controllers", "events"};
    return keys;
}

bool contains(const std::vector<std::string>& v, const std::string& s) {
    return std::find(v.begin(), v.end(), s) != v.end();
}

/// A place in a vehicle file: the file's name, then the path within it.
std::string at(const std::string& file, const std::string& path) {
    return path.empty() ? file : file + ": " + path;
}

std::vector<std::string> keys_of(const json& object) {
    std::vector<std::string> out;
    if (object.is_object()) {
        for (const auto& item : object.items()) {
            out.push_back(item.key());
        }
    }
    return out;
}

std::string join_names(const std::vector<std::string>& names) {
    std::string out;
    for (const std::string& n : names) {
        out += (out.empty() ? "" : ", ") + n;
    }
    return out;
}

std::string format_number(double v) {
    std::ostringstream s;
    s.precision(12);
    s << v;
    return s.str();
}

void require_object(const json& v, const std::string& where, const std::string& what) {
    if (!v.is_object()) {
        throw ConfigError(where, "expected " + what + ", found " + describe_type(v));
    }
}

void require_string(const json& v, const std::string& where) {
    if (!v.is_string()) {
        throw ConfigError(where, "expected text, found " + describe_type(v));
    }
}

void require_strings(const json& v, const std::string& where) {
    if (!v.is_array()) {
        throw ConfigError(where, "expected a list of texts, found " + describe_type(v));
    }
    for (std::size_t i = 0; i < v.size(); ++i) {
        require_string(v[i], index_path(where, i));
    }
}

void check_allowed(const json& object, const std::vector<std::string>& allowed,
                   const std::string& where) {
    for (const auto& item : object.items()) {
        if (!contains(allowed, item.key())) {
            throw ConfigError(join_path(where, item.key()),
                              "unknown key '" + item.key() + "'." +
                                  did_you_mean(item.key(), allowed) +
                                  " Allowed keys: " + join_names(allowed) + ".");
        }
    }
}

/// Checks the keys of settings in a vehicle file: its setup, a mode, or a phase of a profile
/// (which also has the phase's own keys).
void check_settings(const json& s, const std::string& where, bool phase) {
    require_object(s, where, "an object of settings");
    std::vector<std::string> allowed = vehicle_settings();
    if (phase) {
        for (const char* k :
             {"name", "based_on", "until", "at_start", "lua_at_start", "lua_at_end", "modes",
              "releases"}) {
            allowed.emplace_back(k);
        }
    }
    for (const auto& item : s.items()) {
        if (contains(scenario_settings(), item.key())) {
            throw ConfigError(join_path(where, item.key()),
                              "\"" + item.key() +
                                  "\" belongs to the scenario that flies the vehicle, not to the "
                                  "vehicle file");
        }
    }
    check_allowed(s, allowed, where);
}

bool describes_world(ModelRole role) {
    return role == ModelRole::gravity || role == ModelRole::atmosphere ||
           role == ModelRole::wind || role == ModelRole::perturbation || role == ModelRole::gust ||
           role == ModelRole::magnetic;
}

/// A model whose type describes the world (gravity, atmosphere, wind, third bodies, tides)
/// belongs to the scenario.
void check_vehicle_models(const json& s, const std::string& where,
                          const ModelRegistry& registry) {
    if (!s.is_object() || !s.contains("models") || !s.at("models").is_object()) {
        return;
    }
    for (const auto& item : s.at("models").items()) {
        const json& m = item.value();
        if (!m.is_object() || !m.contains("type") || !m.at("type").is_string()) {
            continue;
        }
        const std::string type = m.at("type").get<std::string>();
        const ModelType* t = registry.find(type);
        if (t != nullptr && describes_world(t->role())) {
            throw ConfigError(join_path(join_path(where, "models"), item.key()),
                              "a model of type '" + type + "' (" +
                                  std::string(to_string(t->role())) +
                                  ") describes the world the vehicle flies in, so it belongs to "
                                  "the scenario, not to the vehicle file");
        }
    }
}

/// A definition of a stored variable whose start is a number: {"initial": 3.0}.
bool is_stored_number(const json& d) {
    return d.is_object() && d.size() == 1 && d.contains("initial") && d.at("initial").is_number();
}

std::pair<double, double> range_of(const json& parameter) {
    if (!parameter.contains("range")) {
        return {-inf, inf};
    }
    const json& r = parameter.at("range");
    return {r[0].is_number() ? r[0].get<double>() : -inf,
            r[1].is_number() ? r[1].get<double>() : inf};
}

void check_number(const json& object, const char* key, const std::string& where) {
    if (!object.contains(key) || !object.at(key).is_number()) {
        throw ConfigError(join_path(where, key),
                          object.contains(key)
                              ? "expected a number, found " + describe_type(object.at(key))
                              : "give \"" + std::string(key) + "\"");
    }
}

/// An uncertainty: the distribution of the real value's deviation from the parameter's value.
void check_uncertainty(const json& u, const std::string& where) {
    require_object(u, where,
                   "the distribution of the deviation from the value, such as "
                   "{\"normal\": {\"sd\": 0.02}}");
    const std::vector<std::string> kinds{"normal", "truncated_normal", "uniform"};
    if (u.size() != 1) {
        throw ConfigError(where, "expected one distribution: " + join_names(kinds));
    }
    const std::string kind = u.begin().key();
    const json& d = u.at(kind);
    const std::string w = join_path(where, kind);
    if (!contains(kinds, kind)) {
        throw ConfigError(w, "unknown distribution '" + kind + "'." + did_you_mean(kind, kinds) +
                                 " Available: " + join_names(kinds) + ".");
    }
    require_object(d, w, "an object of the distribution's numbers");
    if (kind == "normal") {
        check_allowed(d, {"sd"}, w);
        check_number(d, "sd", w);
    } else if (kind == "truncated_normal") {
        check_allowed(d, {"sd", "min", "max"}, w);
        check_number(d, "sd", w);
        check_number(d, "min", w);
        check_number(d, "max", w);
    } else {
        check_allowed(d, {"min", "max"}, w);
        check_number(d, "min", w);
        check_number(d, "max", w);
    }
    if (d.contains("sd") && d.at("sd").get<double>() < 0.0) {
        throw ConfigError(join_path(w, "sd"), "the standard deviation cannot be negative");
    }
    if (d.contains("min") && !(d.at("max").get<double>() > d.at("min").get<double>())) {
        throw ConfigError(w, "\"max\" must be above \"min\"");
    }
}

void check_parameter(const json& p, const std::string& where) {
    require_object(p, where,
                   "an object with the parameter's \"value\" and, if useful, \"unit\", \"range\", "
                   "\"description\" and \"uncertainty\"");
    check_allowed(p, {"value", "unit", "range", "description", "uncertainty"}, where);
    if (p.contains("value") && !p.at("value").is_number()) {
        throw ConfigError(join_path(where, "value"),
                          "expected a number, found " + describe_type(p.at("value")));
    }
    for (const char* k : {"unit", "description"}) {
        if (p.contains(k)) {
            require_string(p.at(k), join_path(where, k));
        }
    }
    if (p.contains("range")) {
        const json& r = p.at("range");
        const bool ok = r.is_array() && r.size() == 2 && (r[0].is_number() || r[0].is_null()) &&
                        (r[1].is_number() || r[1].is_null());
        if (!ok) {
            throw ConfigError(join_path(where, "range"),
                              "expected [min, max], with null for a side without a limit");
        }
        const auto [lo, hi] = range_of(p);
        if (lo > hi) {
            throw ConfigError(join_path(where, "range"), "the minimum is above the maximum");
        }
    }
    if (p.contains("uncertainty")) {
        check_uncertainty(p.at("uncertainty"), join_path(where, "uncertainty"));
    }
}

/// The modes a phase applies: "modes": "name" or a list of names.
std::vector<std::string> phase_modes(const json& phase, const json& modes,
                                     const std::string& where) {
    std::vector<std::string> out;
    if (!phase.is_object() || !phase.contains("modes")) {
        return out;
    }
    const json& m = phase.at("modes");
    const std::string w = join_path(where, "modes");
    if (m.is_string()) {
        out.push_back(m.get<std::string>());
    } else {
        require_strings(m, w);
        for (const json& item : m) {
            out.push_back(item.get<std::string>());
        }
    }
    for (const std::string& name : out) {
        if (!modes.contains(name)) {
            const std::vector<std::string> names = keys_of(modes);
            throw ConfigError(w, "the vehicle has no mode '" + name + "'." +
                                     did_you_mean(name, names) +
                                     (names.empty() ? std::string(" It has no modes.")
                                                    : " Its modes: " + join_names(names) + "."));
        }
    }
    return out;
}

/// Checks a vehicle file on its own: everything that does not need a scenario.
void validate_vehicle(const json& v, const std::string& file, const ModelRegistry& registry) {
    check_allowed(v,
                  {"$schema", "format_version", "kind", "name", "version", "description",
                   "authors", "license", "sources", "fidelity", "keywords", "include", "lua",
                   "parameters", "inputs", "outputs", "setup", "modes", "profiles",
                   "default_profile", "envelope", "checks", "extensions", "plugins"},
                  file);
    check_plugins(v.value("plugins", json()), registry, at(file, "plugins"));
    if (!v.contains("name")) {
        throw ConfigError(file, "a vehicle file needs a \"name\"");
    }
    for (const char* k : {"name", "version", "description", "license", "fidelity"}) {
        if (v.contains(k)) {
            require_string(v.at(k), at(file, k));
        }
    }
    if (v.at("name").get<std::string>().empty()) {
        throw ConfigError(at(file, "name"), "the name cannot be empty");
    }
    for (const char* k : {"authors", "sources", "keywords"}) {
        if (v.contains(k)) {
            require_strings(v.at(k), at(file, k));
        }
    }
    if (v.contains("lua")) {
        const json& lua = v.at("lua");
        require_object(lua, at(file, "lua"), "an object with \"scripts\"");
        check_allowed(lua, {"scripts"}, at(file, "lua"));
        if (lua.contains("scripts")) {
            require_object(lua.at("scripts"), at(file, "lua.scripts"),
                           "an object of named scripts");
        }
    }
    const json setup = v.value("setup", json::object());
    check_settings(setup, at(file, "setup"), false);
    check_vehicle_models(setup, at(file, "setup"), registry);
    const json variables = setup.value("variables", json::object());

    // Parameters, inputs and outputs.
    const json parameters = v.value("parameters", json::object());
    require_object(parameters, at(file, "parameters"), "an object of named parameters");
    for (const auto& item : parameters.items()) {
        const std::string w = at(file, join_path("parameters", item.key()));
        check_parameter(item.value(), w);
        if (variables.is_object() && variables.contains(item.key())) {
            if (item.value().contains("value")) {
                throw ConfigError(join_path(w, "value"),
                                  "the vehicle's variables define '" + item.key() +
                                      "' already, with its starting value; give the value in "
                                      "one place");
            }
            if (!is_stored_number(variables.at(item.key()))) {
                throw ConfigError(w, "a parameter is a stored variable; the vehicle defines '" +
                                         item.key() +
                                         "' otherwise. Make it {\"initial\": <number>}, or "
                                         "declare it as an input");
            }
        }
        if (item.value().contains("value")) {
            const double value = item.value().at("value").get<double>();
            const auto [lo, hi] = range_of(item.value());
            if (value < lo || value > hi) {
                throw ConfigError(join_path(w, "value"), "the value is outside the range");
            }
        }
    }
    const json inputs = v.value("inputs", json::object());
    require_object(inputs, at(file, "inputs"), "an object of named inputs");
    for (const auto& item : inputs.items()) {
        const std::string w = at(file, join_path("inputs", item.key()));
        require_object(item.value(), w,
                       "an object with the input's \"unit\", \"description\" and, if it has one, "
                       "\"default\"");
        check_allowed(item.value(), {"unit", "description", "default"}, w);
        for (const char* k : {"unit", "description"}) {
            if (item.value().contains(k)) {
                require_string(item.value().at(k), join_path(w, k));
            }
        }
        if (parameters.contains(item.key())) {
            throw ConfigError(w, "'" + item.key() + "' is a parameter too; a name is either");
        }
        if (item.value().contains("default") && variables.is_object() &&
            variables.contains(item.key())) {
            throw ConfigError(join_path(w, "default"),
                              "the vehicle's variables define '" + item.key() +
                                  "' already, which is its default; give it in one place");
        }
    }
    const json outputs = v.value("outputs", json::object());
    require_object(outputs, at(file, "outputs"),
                   "an object of variable names and their descriptions");
    for (const auto& item : outputs.items()) {
        require_string(item.value(), at(file, join_path("outputs", item.key())));
    }

    // Modes and profiles.
    const json modes = v.value("modes", json::object());
    require_object(modes, at(file, "modes"), "an object of named modes");
    for (const auto& item : modes.items()) {
        const std::string w = at(file, join_path("modes", item.key()));
        check_settings(item.value(), w, false);
        check_vehicle_models(item.value(), w, registry);
    }
    const json profiles = v.value("profiles", json::object());
    require_object(profiles, at(file, "profiles"), "an object of named profiles");
    for (const auto& item : profiles.items()) {
        const std::string w = at(file, join_path("profiles", item.key()));
        require_object(item.value(), w, "an object with \"phases\" and a \"description\"");
        check_allowed(item.value(), {"description", "phases"}, w);
        if (item.value().contains("description")) {
            require_string(item.value().at("description"), join_path(w, "description"));
        }
        if (!item.value().contains("phases") || !item.value().at("phases").is_array() ||
            item.value().at("phases").empty()) {
            throw ConfigError(join_path(w, "phases"), "a profile is a list of phases");
        }
        const json& phases = item.value().at("phases");
        std::vector<std::string> names;
        for (std::size_t i = 0; i < phases.size(); ++i) {
            const std::string pw = index_path(join_path(w, "phases"), i);
            check_settings(phases[i], pw, true);
            check_vehicle_models(phases[i], pw, registry);
            if (!phases[i].contains("name") || !phases[i].at("name").is_string()) {
                throw ConfigError(pw, "every phase needs a \"name\"");
            }
            const std::string name = phases[i].at("name").get<std::string>();
            if (contains(names, name)) {
                throw ConfigError(join_path(pw, "name"),
                                  "there is already a phase named '" + name + "'");
            }
            names.push_back(name);
            phase_modes(phases[i], modes, pw);
        }
    }
    if (v.contains("default_profile")) {
        const std::string w = at(file, "default_profile");
        require_string(v.at("default_profile"), w);
        const std::string name = v.at("default_profile").get<std::string>();
        if (!profiles.contains(name)) {
            throw ConfigError(w, "there is no profile '" + name + "'." +
                                     did_you_mean(name, keys_of(profiles)));
        }
    } else if (profiles.size() > 1) {
        throw ConfigError(at(file, "default_profile"),
                          "the vehicle has several profiles; name the one flown when a scenario "
                          "does not choose");
    }
    if (v.contains("envelope")) {
        const std::string w = at(file, "envelope");
        require_object(v.at("envelope"), w,
                       "an object of variables and their limits, such as "
                       "{\"aero.mach\": {\"max\": 3.5}}");
        for (const auto& item : v.at("envelope").items()) {
            const std::string iw = join_path(w, item.key());
            require_object(item.value(), iw, "{\"min\": ..., \"max\": ...}");
            check_allowed(item.value(), {"min", "max"}, iw);
            if (item.value().empty()) {
                throw ConfigError(iw, "give \"min\", \"max\" or both");
            }
            for (const char* k : {"min", "max"}) {
                if (item.value().contains(k)) {
                    check_number(item.value(), k, iw);
                }
            }
            if (item.value().contains("min") && item.value().contains("max") &&
                !(item.value().at("max").get<double>() > item.value().at("min").get<double>())) {
                throw ConfigError(iw, "\"max\" must be above \"min\"");
            }
        }
    }
    if (v.contains("checks")) {
        const std::string w = at(file, "checks");
        const json& checks = v.at("checks");
        if (!checks.is_array()) {
            throw ConfigError(w, "expected a list of check cases");
        }
        std::vector<std::string> names;
        for (std::size_t i = 0; i < checks.size(); ++i) {
            const std::string cw = index_path(w, i);
            const json& c = checks[i];
            require_object(c, cw,
                           "a check case: {\"name\", \"scenario\", \"recorder\", "
                           "\"reference\", \"tolerances\"}");
            check_allowed(c, {"name", "description", "scenario", "recorder", "reference", "tolerances"},
                          cw);
            for (const char* k : {"name", "scenario", "recorder", "reference"}) {
                if (!c.contains(k)) {
                    throw ConfigError(cw, std::string("a check case needs \"") + k + "\"");
                }
                require_string(c.at(k), join_path(cw, k));
            }
            if (c.contains("description")) {
                require_string(c.at("description"), join_path(cw, "description"));
            }
            {
                const auto format = format_of_extension(c.at("reference").get<std::string>());
                if (format != FileFormat::json && format != FileFormat::csv) {
                    throw ConfigError(join_path(cw, "reference"),
                                      "a reference is a .json or .csv file, as Flukt writes "
                                      "recorders");
                }
            }
            const std::string name = c.at("name").get<std::string>();
            if (contains(names, name)) {
                throw ConfigError(join_path(cw, "name"),
                                  "there is already a check case named '" + name + "'");
            }
            names.push_back(name);
            if (c.contains("tolerances")) {
                const std::string tw = join_path(cw, "tolerances");
                require_object(c.at("tolerances"), tw,
                               "an object of columns (or \"default\") and their tolerances");
                for (const auto& t : c.at("tolerances").items()) {
                    const std::string ttw = join_path(tw, t.key());
                    require_object(t.value(), ttw, "{\"atol\": ..., \"rtol\": ...}");
                    check_allowed(t.value(), {"atol", "rtol"}, ttw);
                    for (const char* k : {"atol", "rtol"}) {
                        if (t.value().contains(k)) {
                            check_number(t.value(), k, ttw);
                            if (t.value().at(k).get<double>() < 0.0) {
                                throw ConfigError(join_path(ttw, k), "cannot be negative");
                            }
                        }
                    }
                }
            }
        }
    }
    if (v.contains("extensions")) {
        check_extensions(v.at("extensions"), at(file, "extensions"));
    }
}

/// A vehicle file, read, with its includes merged and checked.
struct LoadedVehicle {
    json v;
    std::string sha256;
    std::vector<std::string> read; ///< The file and its included files.
};

LoadedVehicle load_vehicle(const std::string& name, const std::string& base_dir,
                           const std::string& where, const FileProvider& files,
                           const ModelRegistry& registry) {
    LoadedVehicle out;
    std::string text;
    try {
        text = files.read(name, base_dir);
    } catch (const ConfigError&) {
        throw;
    } catch (const Error& e) {
        throw ConfigError(where, e.what());
    }
    const std::string full = resolve_path(name, base_dir);
    out.sha256 = sha256_hex(text);
    json v = parse_json(text, full);
    if (!v.is_object()) {
        throw ConfigError(name, "a vehicle file holds an object");
    }
    if (v.value("kind", json()) != "vehicle") {
        throw ConfigError(at(name, "kind"),
                          v.contains("kind")
                              ? "a vehicle file says \"kind\": \"vehicle\"; this one says " +
                                    v.at("kind").dump()
                              : "a vehicle file says \"kind\": \"vehicle\"; this one has no "
                                "\"kind\". A file of settings is merged with \"include\"");
    }
    if (!v.contains("format_version") || !v.at("format_version").is_number_integer() ||
        v.at("format_version").get<int>() != 1) {
        throw ConfigError(at(name, "format_version"),
                          "this version of the software reads vehicle files of "
                          "\"format_version\": 1");
    }
    out.read.push_back(full);
    if (v.contains("include")) {
        v = expand_includes(v, parent_folder(full), files, out.read);
    }
    validate_vehicle(v, name, registry);
    out.v = std::move(v);
    return out;
}

/// The identifiers in an expression, with the dotted parts of names: "a.b + 2 * c" gives a.b
/// and c. Numbers, with their exponents, are skipped.
std::vector<std::string> identifiers(const std::string& s) {
    std::vector<std::string> out;
    const std::size_t n = s.size();
    std::size_t i = 0;
    auto alnum = [](char c) { return std::isalnum(static_cast<unsigned char>(c)) != 0; };
    while (i < n) {
        const char c = s[i];
        if (std::isdigit(static_cast<unsigned char>(c)) != 0 ||
            (c == '.' && i + 1 < n && std::isdigit(static_cast<unsigned char>(s[i + 1])) != 0)) {
            ++i;
            while (i < n && (alnum(s[i]) || s[i] == '.' ||
                             ((s[i] == '+' || s[i] == '-') && (s[i - 1] == 'e' || s[i - 1] == 'E')))) {
                ++i;
            }
        } else if (std::isalpha(static_cast<unsigned char>(c)) != 0 || c == '_') {
            std::size_t j = i;
            while (j < n && (alnum(s[j]) || s[j] == '_' || s[j] == '.')) {
                ++j;
            }
            out.push_back(s.substr(i, j - i));
            i = j;
        } else {
            ++i;
        }
    }
    return out;
}

/// Keys whose text values are not expressions: names, types, file names and the like.
bool names_no_variables(const std::string& key) {
    static const std::vector<std::string> keys{
        "type",     "frame",  "shape",  "description", "name",     "lua",
        "callback", "table",  "out_of_range", "method", "sequence", "based_on",
        "next",     "modes",  "unit",   "attitude",    "coefficients", "file"};
    return contains(keys, key);
}

/// Throws if the vehicle's own settings refer to a name that only the scenario defines.
/// `where` is the path in the vehicle file `file`.
void check_references(const json& node, const std::string& where, const std::string& file,
                      const std::vector<std::string>& scenario_only) {
    auto check = [&](const std::string& token, const std::string& w) {
        for (const std::string& n : scenario_only) {
            if (token == n || token.starts_with(n + ".")) {
                throw ConfigError(at(file, w), "the vehicle refers to '" + n +
                                         "', which only the scenario defines. A vehicle refers "
                                         "only to built-in variables, its own names, its "
                                         "parameters and its inputs; declare '" +
                                         n + "' as an input or a parameter of the vehicle");
            }
        }
    };
    if (node.is_object()) {
        for (const auto& item : node.items()) {
            const std::string w = join_path(where, item.key());
            if (item.value().is_string() && names_no_variables(item.key())) {
                continue;
            }
            if ((item.key() == "at_start" || item.key() == "set") && item.value().is_object()) {
                for (const auto& a : item.value().items()) {
                    check(a.key(), join_path(w, a.key()));
                }
            }
            check_references(item.value(), w, file, scenario_only);
        }
    } else if (node.is_array()) {
        for (std::size_t i = 0; i < node.size(); ++i) {
            check_references(node[i], index_path(where, i), file, scenario_only);
        }
    } else if (node.is_string()) {
        for (const std::string& token : identifiers(node.get<std::string>())) {
            check(token, where);
        }
    }
}

/// Applies a scenario's change to one of the profile's phases. Settings combine as changes do,
/// so that a removal still removes what earlier phases gave; assignments at the start merge;
/// everything else is replaced.
json change_phase(const json& phase, const json& change) {
    json out = phase;
    for (const auto& item : change.items()) {
        const std::string& k = item.key();
        if (contains(phase_settings(), k)) {
            out[k] = out.contains(k) ? combine_changes(out.at(k), item.value()) : item.value();
        } else if (k == "at_start" && out.contains(k) && item.value().is_object()) {
            out[k] = merge_settings(out.at(k), item.value());
        } else if (item.value().is_null()) {
            out.erase(k);
        } else {
            out[k] = item.value();
        }
    }
    return out;
}

/// Applies a phase's modes: their settings in order, then the phase's own.
json apply_modes(const json& phase, const json& modes, const std::string& where) {
    const std::vector<std::string> names = phase_modes(phase, modes, where);
    if (!phase.is_object() || !phase.contains("modes")) {
        return phase;
    }
    json combined = json::object();
    for (const std::string& n : names) {
        combined = combine_changes(combined, modes.at(n));
    }
    json own = json::object();
    json out = json::object();
    for (const auto& item : phase.items()) {
        if (item.key() == "modes") {
            continue;
        }
        if (contains(phase_settings(), item.key())) {
            own[item.key()] = item.value();
        } else {
            out[item.key()] = item.value();
        }
    }
    const json settings = combine_changes(combined, own);
    for (const auto& item : settings.items()) {
        out[item.key()] = item.value();
    }
    return out;
}

/// The names that settings define in the named sections.
void collect_names(const json& s, std::map<std::string, std::set<std::string>>& names) {
    if (!s.is_object()) {
        return;
    }
    for (const std::string& section : named_sections()) {
        if (s.contains(section) && s.at(section).is_object()) {
            for (const auto& item : s.at(section).items()) {
                names[section].insert(item.key());
            }
        }
    }
}

/// A Monte Carlo study's "vehicle_uncertainties": the vehicle's uncertainties as dispersions
/// of its parameters, centred on their values. The study's own dispersion of a parameter wins.
void apply_uncertainties(json& root, const json& parameters, const json& values) {
    if (!root.contains("monte_carlo") || !root.at("monte_carlo").is_object() ||
        !root.at("monte_carlo").contains("vehicle_uncertainties")) {
        return;
    }
    json& mc = root["monte_carlo"];
    const json chosen = mc.at("vehicle_uncertainties");
    mc.erase("vehicle_uncertainties");
    const std::string w = "monte_carlo.vehicle_uncertainties";
    std::vector<std::string> with_uncertainty;
    for (const auto& item : parameters.items()) {
        if (item.value().contains("uncertainty")) {
            with_uncertainty.push_back(item.key());
        }
    }
    std::vector<std::string> names;
    if (chosen.is_boolean()) {
        if (chosen.get<bool>()) {
            names = with_uncertainty;
        }
    } else if (chosen.is_array()) {
        for (std::size_t i = 0; i < chosen.size(); ++i) {
            const std::string n = get_string(chosen[i], index_path(w, i));
            if (!contains(with_uncertainty, n)) {
                throw ConfigError(index_path(w, i),
                                  "the vehicle has no parameter '" + n + "' with an uncertainty." +
                                      did_you_mean(n, with_uncertainty) +
                                      (with_uncertainty.empty()
                                           ? std::string(" None of its parameters has one.")
                                           : " Those with one: " + join_names(with_uncertainty) +
                                                 "."));
            }
            names.push_back(n);
        }
    } else {
        throw ConfigError(w, "expected true (all the vehicle's uncertainties), false, or a list "
                             "of parameter names");
    }
    if (!mc.contains("dispersions")) {
        mc["dispersions"] = json::object();
    }
    json& dispersions = mc["dispersions"];
    require_object(dispersions, "monte_carlo.dispersions", "an object of dispersions");
    for (const std::string& n : names) {
        if (dispersions.contains(n)) {
            continue;
        }
        const json& u = parameters.at(n).at("uncertainty");
        const std::string kind = u.begin().key();
        const json& d = u.at(kind);
        const double value = values.at(n).get<double>();
        if (kind == "normal") {
            dispersions[n] = {{"normal", {{"mean", value}, {"sd", d.at("sd")}}}};
        } else if (kind == "truncated_normal") {
            dispersions[n] = {{"truncated_normal",
                               {{"mean", value},
                                {"sd", d.at("sd")},
                                {"min", value + d.at("min").get<double>()},
                                {"max", value + d.at("max").get<double>()}}}};
        } else {
            dispersions[n] = {{"uniform",
                               {{"min", value + d.at("min").get<double>()},
                                {"max", value + d.at("max").get<double>()}}}};
        }
    }
}

/// Merges the vehicle file that `root` names into it.
void apply_vehicle(json& root, const std::string& base_dir, const FileProvider& files,
                   const ModelRegistry& registry, PreparedConfig& out) {
    const json& ref_in = root.at("vehicle");
    json ref;
    if (ref_in.is_string()) {
        ref = json{{"file", ref_in}};
    } else if (ref_in.is_object()) {
        ref = ref_in;
    } else {
        throw ConfigError("vehicle", "expected the vehicle file's name, or an object with \"file\" "
                                     "and, if needed, \"profile\", \"parameters\", \"inputs\" "
                                     "and \"changes\"");
    }
    check_allowed(ref, {"file", "profile", "parameters", "inputs", "changes", "outside_envelope"},
                  "vehicle");
    bool stop_outside = false;
    if (ref.contains("outside_envelope")) {
        const json& o = ref.at("outside_envelope");
        if (o != "warn" && o != "stop") {
            throw ConfigError("vehicle.outside_envelope",
                              "expected \"warn\" (the default: logged, and warned about at the "
                              "end) or \"stop\" (the run ends there)");
        }
        stop_outside = o == "stop";
    }
    if (!ref.contains("file")) {
        throw ConfigError("vehicle", "name the vehicle file: \"file\": \"<file>\"");
    }
    const std::string name = get_string(ref.at("file"), "vehicle.file");
    LoadedVehicle loaded = load_vehicle(name, base_dir, "vehicle.file", files, registry);
    json v = std::move(loaded.v);
    if (v.at("format_version") != root.value("format_version", json())) {
        throw ConfigError("vehicle.file", "the vehicle file must have the same "
                                          "\"format_version\" as the configuration that flies it");
    }
    // File names in the vehicle file are relative to it; make them relative to this one.
    const std::string prefix = parent_folder(name);
    v.erase("extensions");
    v.erase("checks");
    prefix_data_paths(v, prefix);
    if (v.contains("lua") && v.at("lua").contains("scripts")) {
        for (auto& item : v["lua"]["scripts"].items()) {
            if (item.value().is_string()) {
                item.value() = resolve_path(item.value().get<std::string>(), prefix);
            }
        }
    }

    const json scenario_setup = root.contains("setup") ? root.at("setup") : json::object();
    require_object(scenario_setup, "setup", "an object");
    const json modes = v.value("modes", json::object());
    const json profiles = v.value("profiles", json::object());
    const json parameters = v.value("parameters", json::object());
    const json inputs = v.value("inputs", json::object());
    json setup = v.value("setup", json::object());

    // What the vehicle itself writes, to check what it refers to once the scenario's names are
    // known.
    json own = json::object();
    own["setup"] = setup;
    own["modes"] = modes;
    own["profiles"] = profiles;
    own["envelope"] = keys_of(v.value("envelope", json::object()));
    for (const auto& item : inputs.items()) {
        if (item.value().contains("default")) {
            own["inputs"][item.key()]["default"] = item.value().at("default");
        }
    }

    // The scenario's changes to the vehicle's settings.
    if (ref.contains("changes")) {
        const json& c = ref.at("changes");
        check_settings(c, "vehicle.changes", false);
        check_vehicle_models(c, "vehicle.changes", registry);
        setup = merge_settings(setup, c);
    }
    if (!setup.contains("variables") || setup.at("variables").is_null()) {
        setup["variables"] = json::object();
    }
    json& vars = setup.at("variables");
    require_object(vars, at(name, "setup.variables"), "an object of named variables");

    // Parameters: their values, from the scenario or the vehicle.
    VehicleInterface vi;
    json values = json::object();
    json given = ref.value("parameters", json::object());
    require_object(given, "vehicle.parameters", "an object of the parameters' values");
    for (auto& item : given.items()) {
        const std::string w = join_path("vehicle.parameters", item.key());
        if (!parameters.contains(item.key())) {
            const std::vector<std::string> names = keys_of(parameters);
            throw ConfigError(w, "the vehicle has no parameter '" + item.key() + "'." +
                                     did_you_mean(item.key(), names) +
                                     (names.empty() ? std::string(" It has none.")
                                                    : " Its parameters: " + join_names(names) +
                                                          "."));
        }
        // A value with a unit, in the parameter's unit.
        item.value() =
            without_unit(item.value(), parameters.at(item.key()).value("unit", std::string()), w,
                         "the parameter '" + item.key() + "'");
        if (!item.value().is_number()) {
            throw ConfigError(w, "expected a number, found " + describe_type(item.value()));
        }
    }
    for (const auto& item : parameters.items()) {
        const std::string& p = item.key();
        const json& spec = item.value();
        const std::string unit = spec.value("unit", std::string());
        double value = 0.0;
        if (given.contains(p)) {
            value = given.at(p).get<double>();
        } else if (spec.contains("value")) {
            value = spec.at("value").get<double>();
        } else if (vars.contains(p) && is_stored_number(vars.at(p))) {
            value = vars.at(p).at("initial").get<double>();
        } else if (vars.contains(p)) {
            throw ConfigError(join_path("vehicle.changes.variables", p),
                              "'" + p + "' is a parameter of the vehicle, a stored variable; set "
                              "its value under \"vehicle\": {\"parameters\": ...}");
        } else {
            throw ConfigError("vehicle.parameters",
                              "the vehicle needs a value for its parameter '" + p + "'" +
                                  (spec.contains("description")
                                       ? " (" + spec.at("description").get<std::string>() + ")"
                                       : std::string()) +
                                  "; give it under \"vehicle\": {\"parameters\": {\"" + p +
                                  "\": ...}}");
        }
        const auto [lo, hi] = range_of(spec);
        if (value < lo || value > hi) {
            throw ConfigError(given.contains(p) ? join_path("vehicle.parameters", p)
                                                : at(name, join_path("parameters", p)),
                              "'" + p + "' is " + format_number(value) +
                                  (unit.empty() ? "" : " " + unit) +
                                  ", outside the vehicle's range [" + format_number(lo) + ", " +
                                  format_number(hi) + "]");
        }
        vars[p] = json{{"initial", value}};
        values[p] = value;
        vi.parameters.push_back({p, unit, spec.value("description", std::string()), lo, hi});
    }

    // Inputs: their definitions, from the scenario or the vehicle.
    const json defined = ref.value("inputs", json::object());
    require_object(defined, "vehicle.inputs", "an object of the inputs' definitions");
    for (const auto& item : defined.items()) {
        if (!inputs.contains(item.key())) {
            const std::vector<std::string> names = keys_of(inputs);
            throw ConfigError(join_path("vehicle.inputs", item.key()),
                              "the vehicle has no input '" + item.key() + "'." +
                                  did_you_mean(item.key(), names) +
                                  (names.empty() ? std::string(" It has none.")
                                                 : " Its inputs: " + join_names(names) + "."));
        }
    }
    for (const auto& item : inputs.items()) {
        const std::string& i = item.key();
        const json& spec = item.value();
        if (defined.contains(i)) {
            vars[i] = defined.at(i);
        } else if (spec.contains("default")) {
            vars[i] = spec.at("default");
        } else if (!vars.contains(i)) {
            throw ConfigError("vehicle.inputs",
                              "the vehicle needs its input '" + i + "'" +
                                  (spec.contains("description")
                                       ? " (" + spec.at("description").get<std::string>() + ")"
                                       : std::string()) +
                                  "; define it under \"vehicle\": {\"inputs\": {\"" + i +
                                  "\": ...}}");
        }
        vi.inputs.push_back(
            {i, spec.value("unit", std::string()), spec.value("description", std::string())});
    }
    const json outputs = v.value("outputs", json::object());
    for (const auto& item : outputs.items()) {
        vi.outputs.emplace_back(item.key(), item.value().get<std::string>());
    }

    // What the vehicle defines, and what the scenario may not define again.
    std::map<std::string, std::set<std::string>> vehicle_names;
    collect_names(setup, vehicle_names);
    for (const auto& item : modes.items()) {
        collect_names(item.value(), vehicle_names);
    }
    for (const auto& item : profiles.items()) {
        for (const json& phase : item.value().at("phases")) {
            collect_names(phase, vehicle_names);
        }
    }
    static const std::map<std::string, std::string> what{{"variables", "the variable"},
                                                         {"models", "the model"},
                                                         {"controllers", "the controller"},
                                                         {"events", "the event"}};
    for (const std::string& section : named_sections()) {
        if (!scenario_setup.contains(section) || !scenario_setup.at(section).is_object()) {
            continue;
        }
        for (const auto& item : scenario_setup.at(section).items()) {
            const std::string& n = item.key();
            if (!vehicle_names[section].contains(n)) {
                continue;
            }
            std::string how = "a scenario changes the vehicle under \"vehicle\": {\"changes\": "
                              "...}";
            if (parameters.contains(n)) {
                how = "it is a parameter of the vehicle: set it under \"vehicle\": "
                      "{\"parameters\": ...}";
            } else if (inputs.contains(n)) {
                how = "it is an input of the vehicle: define it under \"vehicle\": {\"inputs\": "
                      "...}";
            }
            throw ConfigError(join_path(join_path("setup", section), n),
                              "the vehicle file defines " + what.at(section) + " '" + n + "'; " +
                                  how);
        }
    }
    if (scenario_setup.contains("vehicle")) {
        throw ConfigError("setup.vehicle",
                          "the vehicle's mass properties belong to its vehicle file; change them "
                          "under \"vehicle\": {\"changes\": {\"vehicle\": ...}}");
    }
    for (const char* key : {"motion", "lua_after_step"}) {
        if (scenario_setup.contains(key) && setup.contains(key)) {
            throw ConfigError(join_path("setup", key),
                              std::string("the vehicle file sets \"") + key +
                                  "\"; a scenario changes the vehicle under \"vehicle\": "
                                  "{\"changes\": ...}, or a phase's under \"phases\"");
        }
    }

    // The names only the scenario defines, which the vehicle may not refer to.
    std::vector<std::string> scenario_only;
    auto collect_scenario = [&](const json& s) {
        std::map<std::string, std::set<std::string>> names;
        collect_names(s, names);
        for (const char* section : {"variables", "models", "controllers"}) {
            for (const std::string& n : names[section]) {
                if (!vehicle_names[section].contains(n) && !contains(scenario_only, n)) {
                    scenario_only.push_back(n);
                }
            }
        }
    };
    collect_scenario(scenario_setup);
    const json phases_in = root.contains("phases") ? root.at("phases") : json();
    if (phases_in.is_array()) {
        for (const json& p : phases_in) {
            collect_scenario(p);
        }
    } else if (phases_in.is_object()) {
        for (const auto& item : phases_in.items()) {
            collect_scenario(item.value());
        }
    }
    check_references(own, "", name, scenario_only);

    // The phases: the profile's, changed by the scenario, or the scenario's own.
    std::string profile;
    json phases;
    if (phases_in.is_array()) {
        if (ref.contains("profile")) {
            throw ConfigError("vehicle.profile",
                              "this configuration gives its own list of phases, which replaces "
                              "the vehicle's profiles; leave out \"profile\" (set it to null "
                              "to remove one that an included file gives), or change the "
                              "profile's phases by name with \"phases\": {...}");
        }
        phases = phases_in;
    } else {
        if (!phases_in.is_null() && !phases_in.is_object()) {
            throw ConfigError("phases", "expected a list of phases, or an object of changes to "
                                        "the profile's phases by name");
        }
        if (ref.contains("profile")) {
            profile = get_string(ref.at("profile"), "vehicle.profile");
        } else if (v.contains("default_profile")) {
            profile = v.at("default_profile").get<std::string>();
        } else if (profiles.size() == 1) {
            profile = profiles.begin().key();
        }
        if (!profile.empty()) {
            if (!profiles.contains(profile)) {
                const std::vector<std::string> names = keys_of(profiles);
                throw ConfigError("vehicle.profile",
                                  "the vehicle has no profile '" + profile + "'." +
                                      did_you_mean(profile, names) +
                                      (names.empty() ? std::string(" It has no profiles.")
                                                     : " Its profiles: " + join_names(names) +
                                                           "."));
            }
            phases = profiles.at(profile).at("phases");
            if (phases_in.is_object()) {
                std::vector<std::string> names;
                for (const json& p : phases) {
                    names.push_back(p.at("name").get<std::string>());
                }
                for (const auto& item : phases_in.items()) {
                    const std::string w = join_path("phases", item.key());
                    const auto it = std::find(names.begin(), names.end(), item.key());
                    if (it == names.end()) {
                        throw ConfigError(w, "the profile '" + profile + "' has no phase '" +
                                                 item.key() + "'." +
                                                 did_you_mean(item.key(), names) +
                                                 " Its phases: " + join_names(names) + ".");
                    }
                    require_object(item.value(), w, "an object of changes to the phase");
                    if (item.value().contains("name")) {
                        throw ConfigError(join_path(w, "name"), "a change cannot rename a phase");
                    }
                    json& phase = phases[static_cast<std::size_t>(it - names.begin())];
                    phase = change_phase(phase, item.value());
                }
            }
        } else if (phases_in.is_object()) {
            throw ConfigError("phases", "the vehicle has no profile whose phases could be "
                                        "changed by name; give a list of phases");
        }
    }
    if (phases.is_array()) {
        for (std::size_t i = 0; i < phases.size(); ++i) {
            const std::string w =
                profile.empty() ? index_path("phases", i)
                                : at(name, index_path("profiles." + profile + ".phases", i));
            phases[i] = apply_modes(phases[i], modes, w);
        }
        root["phases"] = phases;
    } else {
        root.erase("phases");
    }

    // Lua scripts of the vehicle join the scenario's.
    if (v.contains("lua") && v.at("lua").contains("scripts")) {
        if (!root.contains("run")) {
            root["run"] = json::object();
        }
        require_object(root.at("run"), "run", "an object");
        json& run = root.at("run");
        if (!run.contains("lua")) {
            run["lua"] = json::object();
        }
        require_object(run.at("lua"), "run.lua", "an object");
        if (!run.at("lua").contains("scripts")) {
            run["lua"]["scripts"] = json::object();
        }
        json& scripts = run["lua"]["scripts"];
        require_object(scripts, "run.lua.scripts", "an object of named scripts");
        for (const auto& item : v.at("lua").at("scripts").items()) {
            if (scripts.contains(item.key())) {
                throw ConfigError(join_path("run.lua.scripts", item.key()),
                                  "the vehicle file has a Lua script of this name");
            }
            scripts[item.key()] = item.value();
        }
    }

    // The setup: the vehicle's settings and the scenario's, which define different names.
    for (const auto& item : scenario_setup.items()) {
        if (setup.contains(item.key()) && setup.at(item.key()).is_object() &&
            item.value().is_object()) {
            setup[item.key()] = merge_settings(setup.at(item.key()), item.value());
        } else {
            setup[item.key()] = item.value();
        }
    }
    root["setup"] = std::move(setup);
    root.erase("vehicle");

    const json envelope = v.value("envelope", json::object());
    for (const auto& item : envelope.items()) {
        VehicleInterface::Limit limit;
        limit.variable = item.key();
        if (item.value().contains("min")) {
            limit.min = item.value().at("min").get<double>();
        }
        if (item.value().contains("max")) {
            limit.max = item.value().at("max").get<double>();
        }
        vi.envelope.push_back(limit);
    }
    vi.stop_outside_envelope = stop_outside;
    apply_uncertainties(root, parameters, values);

    vi.record = json{{"file", name},
                     {"name", v.at("name")},
                     {"sha256", loaded.sha256},
                     {"profile", profile.empty() ? json() : json(profile)},
                     {"parameters", values}};
    if (v.contains("version")) {
        vi.record["version"] = v.at("version");
    }
    out.vehicle = std::move(vi);
    out.profile = profile;
    for (const auto& [section, names] : vehicle_names) {
        out.vehicle_names.insert(names.begin(), names.end());
    }
    out.files.insert(out.files.end(), loaded.read.begin(), loaded.read.end());
}

} // namespace

PreparedConfig prepare_configuration(const json& config, const std::string& base_dir,
                                     const FileProvider& files, const ModelRegistry& registry) {
    PreparedConfig out;
    json root = config;
    if (root.is_object() && root.contains("include")) {
        root = expand_includes(root, base_dir, files, out.files);
    }
    if (root.is_object() && root.contains("extensions")) {
        check_extensions(root.at("extensions"), "extensions");
        root.erase("extensions");
    }
    if (root.is_object() && root.contains("vehicle")) {
        apply_vehicle(root, base_dir, files, registry, out);
    } else if (root.is_object() && root.contains("monte_carlo") &&
               root.at("monte_carlo").is_object() &&
               root.at("monte_carlo").contains("vehicle_uncertainties")) {
        throw ConfigError("monte_carlo.vehicle_uncertainties",
                          "the uncertainties come from a vehicle file, and this configuration "
                          "flies none");
    }
    out.config = std::move(root);
    return out;
}

json read_vehicle(const std::string& path, const std::string& base_dir, const FileProvider& files,
                  const ModelRegistry& registry) {
    const LoadedVehicle loaded = load_vehicle(path, base_dir, path, files, registry);
    const json& v = loaded.v;
    json out = json::object();
    out["file"] = path;
    out["sha256"] = loaded.sha256;
    for (const char* k : {"format_version", "name", "version", "description", "authors",
                          "license", "sources", "fidelity", "keywords", "outputs",
                          "default_profile", "envelope", "checks", "extensions"}) {
        if (v.contains(k)) {
            out[k] = v.at(k);
        }
    }
    const json variables =
        v.contains("setup") ? v.at("setup").value("variables", json::object()) : json::object();
    json parameters = json::object();
    const json declared = v.value("parameters", json::object());
    for (const auto& item : declared.items()) {
        json p = item.value();
        if (!p.contains("value") && variables.is_object() && variables.contains(item.key())) {
            p["value"] = variables.at(item.key()).at("initial");
        }
        parameters[item.key()] = p;
    }
    out["parameters"] = parameters;
    json inputs = json::object();
    const json signals = v.value("inputs", json::object());
    for (const auto& item : signals.items()) {
        json i = item.value();
        if (!i.contains("default") && variables.is_object() && variables.contains(item.key())) {
            i["default"] = variables.at(item.key());
        }
        inputs[item.key()] = i;
    }
    out["inputs"] = inputs;
    out["modes"] = keys_of(v.value("modes", json::object()));
    json profiles = json::object();
    const json written = v.value("profiles", json::object());
    for (const auto& item : written.items()) {
        json p = json::object();
        if (item.value().contains("description")) {
            p["description"] = item.value().at("description");
        }
        p["phases"] = json::array();
        for (const json& phase : item.value().at("phases")) {
            p["phases"].push_back(phase.at("name"));
        }
        profiles[item.key()] = p;
    }
    out["profiles"] = profiles;
    if (!out.contains("default_profile") && profiles.size() == 1) {
        out["default_profile"] = profiles.begin().key();
    }
    return out;
}

json read_vehicle(const std::string& path) {
    return read_vehicle(path, "", DiskFileProvider(), *ModelRegistry::with_builtins());
}

namespace {

/// A table of numbers with named columns, as Flukt writes recorders.
struct Reference {
    std::vector<std::string> columns;
    std::vector<std::vector<double>> rows;
};

/// A reference written as JSON or CSV (its file's extension says which), the first column
/// being the time.
Reference read_reference(const std::string& text, const std::string& source) {
    const ResultTable table = decode(text, format_of(source), source);
    Reference out;
    for (const ResultColumn& c : table.columns) {
        if (c.kind == ResultColumn::Kind::text) {
            throw Error(source + ": the column '" + c.name + "' holds text, not numbers");
        }
        out.columns.push_back(c.name);
    }
    const std::size_t rows = table.rows();
    if (out.columns.empty() || rows == 0) {
        throw Error(source + " holds no rows of results");
    }
    if (out.columns.front() != "time") {
        throw Error(source + ": the first column must be \"time\"");
    }
    for (std::size_t r = 0; r < rows; ++r) {
        std::vector<double> row;
        for (const ResultColumn& c : table.columns) {
            row.push_back(c.numbers[r]);
        }
        out.rows.push_back(std::move(row));
    }
    return out;
}

/// Compares a recording with a reference, row by row at the reference's times, column by
/// column within the tolerances. Fills `result` and returns whether every value is within.
bool compare(const Recording& recording, const Reference& reference, const json& tolerances,
             json& result) {
    const std::vector<double>& times = recording.column("time");
    std::vector<std::string> compared;
    std::vector<const std::vector<double>*> ours;
    std::vector<double> atol, rtol;
    for (std::size_t c = 1; c < reference.columns.size(); ++c) {
        const std::string& name = reference.columns[c];
        const json* tol = nullptr;
        if (tolerances.contains(name)) {
            tol = &tolerances.at(name);
        } else if (tolerances.contains("default")) {
            tol = &tolerances.at("default");
        } else {
            throw Error("no tolerance for the column '" + name +
                        "'; give one under \"tolerances\", or a \"default\"");
        }
        compared.push_back(name);
        ours.push_back(&recording.column(name));
        atol.push_back(tol->value("atol", 0.0));
        rtol.push_back(tol->value("rtol", 0.0));
    }
    // Rows are matched by time. Times that the integrator locates (events, the ends of phases,
    // and rows counted from them) move a little with its steps, so a row matches within the
    // tolerance of "time" (or the default), and always within 1e-9 of the time.
    const json* time_tol = tolerances.contains("time")      ? &tolerances.at("time")
                           : tolerances.contains("default") ? &tolerances.at("default")
                                                            : nullptr;
    const double time_atol = time_tol ? time_tol->value("atol", 0.0) : 0.0;
    const double time_rtol = time_tol ? time_tol->value("rtol", 0.0) : 0.0;
    json worst_time;
    double worst_time_ratio = -1.0;

    std::vector<json> worst(compared.size());
    std::vector<double> worst_ratio(compared.size(), -1.0);
    bool passed = true;
    std::size_t j = 0;
    for (const std::vector<double>& row : reference.rows) {
        const double t = row[0];
        const double window =
            std::max(1e-9 * std::max(1.0, std::abs(t)), time_atol + time_rtol * std::abs(t));
        while (j < times.size() && times[j] < t - window) {
            ++j;
        }
        // The nearest row within the window; of rows at the same time (the end of a phase and
        // the start of the next), the first not yet matched.
        std::size_t best = times.size();
        for (std::size_t k = j; k < times.size() && times[k] <= t + window; ++k) {
            if (best == times.size() || std::abs(times[k] - t) < std::abs(times[best] - t)) {
                best = k;
            }
        }
        if (best == times.size()) {
            throw Error("the recorder has no row at the reference's time " + format_number(t) +
                        " s (within " + format_number(window) +
                        " s); record at the reference's times, or allow more under "
                        "\"tolerances\": \"time\"");
        }
        j = best;
        const double time_difference = std::abs(times[j] - t);
        if (time_difference / window > worst_time_ratio) {
            worst_time_ratio = time_difference / window;
            worst_time = json{{"column", "time"},
                              {"time", t},
                              {"value", times[j]},
                              {"reference", t},
                              {"difference", time_difference},
                              {"allowed", window}};
        }
        for (std::size_t c = 0; c < compared.size(); ++c) {
            const double ref = row[c + 1];
            const double value = (*ours[c])[j];
            const double allowed = atol[c] + rtol[c] * std::abs(ref);
            double difference = std::abs(value - ref);
            if (std::isnan(ref) && std::isnan(value)) {
                difference = 0.0;
            } else if (std::isnan(difference)) {
                difference = std::numeric_limits<double>::infinity();
            }
            const double ratio =
                allowed > 0.0 ? difference / allowed : (difference > 0.0 ? inf : 0.0);
            if (difference > allowed) {
                passed = false;
            }
            if (ratio > worst_ratio[c]) {
                worst_ratio[c] = ratio;
                worst[c] = json{{"column", compared[c]},  {"time", t},
                                {"value", value},         {"reference", ref},
                                {"difference", difference}, {"allowed", allowed}};
            }
        }
        ++j;
    }
    result["rows"] = reference.rows.size();
    if (!worst_time.is_null()) {
        worst.push_back(worst_time);
    }
    result["largest_differences"] = worst;
    return passed;
}

} // namespace

json check_vehicle(const std::string& path, bool run, const std::string& base_dir,
                   const SetupOptions& options) {
    const DiskFileProvider disk;
    const FileProvider& files = options.files ? *options.files : disk;
    SetupOptions opt = options;
    if (!opt.registry) {
        opt.registry = ModelRegistry::with_builtins();
    }
    json report = json::object();
    report["vehicle"] = read_vehicle(path, base_dir, files, *opt.registry);
    const std::string folder = parent_folder(resolve_path(path, base_dir));
    json results = json::array();
    bool all = true;
    for (const json& c : report["vehicle"].value("checks", json::array())) {
        json r = json::object();
        r["name"] = c.at("name");
        r["ran"] = run;
        try {
            const std::string scenario =
                resolve_path(c.at("scenario").get<std::string>(), folder);
            const json config = parse_json(files.read(scenario, ""), scenario);
            const auto model = build_model(config, parent_folder(scenario), opt);
            const std::string recorder = c.at("recorder").get<std::string>();
            if (std::none_of(model->recorders.begin(), model->recorders.end(),
                             [&](const RecorderSpec& s) { return s.name == recorder; })) {
                throw Error("the scenario has no recorder '" + recorder + "'");
            }
            bool passed = true;
            if (run) {
                Simulation sim(model);
                const RunStatus status = sim.run();
                if (!status.finished()) {
                    throw Error("the run failed: " + status.message);
                }
                const std::string reference =
                    resolve_path(c.at("reference").get<std::string>(), folder);
                passed = compare(sim.results(recorder),
                                 read_reference(files.read(reference, ""), reference),
                                 c.value("tolerances", json::object()), r);
            }
            r["passed"] = passed;
        } catch (const std::exception& e) {
            r["passed"] = false;
            r["message"] = e.what();
        }
        all = all && r.at("passed").get<bool>();
        results.push_back(std::move(r));
    }
    report["checks"] = std::move(results);
    report["passed"] = all;
    return report;
}

} // namespace flukt
