#include <flukt/core/error.hpp>
#include <flukt/io/files.hpp>
#include <flukt/sim/config.hpp>

#include <algorithm>
#include <functional>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace flukt {

namespace {

bool only_keys(const json& v, std::initializer_list<const char*> keys) {
    for (const auto& item : v.items()) {
        if (std::none_of(keys.begin(), keys.end(),
                         [&](const char* k) { return item.key() == k; })) {
            return false;
        }
    }
    return true;
}

/// A definition that replaces another whole instead of merging with it: a table, a Lua function
/// or a callback. Only objects with nothing but that form's keys count, so that settings which
/// merely contain such a key (run.lua, or a variable named "table") still merge.
bool is_whole_definition(const json& v) {
    if (!v.is_object()) {
        return false;
    }
    if (v.contains("table")) {
        return only_keys(v, {"table", "inputs", "out_of_range", "input_scale", "value_scale"});
    }
    if (v.contains("lua")) {
        return v.at("lua").is_string() && only_keys(v, {"lua", "inputs"});
    }
    if (v.contains("callback")) {
        return only_keys(v, {"callback", "inputs"});
    }
    return false;
}

/// Removes the keys whose value is null, at every level of objects: null means "not there",
/// also where there was nothing to remove (a null in setup, or inside a section that a phase or
/// an including file adds whole).
json without_nulls(const json& v) {
    if (!v.is_object() || is_whole_definition(v)) {
        return v;
    }
    json out = json::object();
    for (const auto& item : v.items()) {
        if (!item.value().is_null()) {
            out[item.key()] = without_nulls(item.value());
        }
    }
    return out;
}

json settings_of(const json& object) {
    json s = json::object();
    for (const char* key : {"variables", "vehicle", "models", "motion", "integrator", "record",
                            "events", "controllers", "lua_after_step"}) {
        if (object.contains(key)) {
            s[key] = object.at(key);
        }
    }
    return s;
}

void check_object(const json& value, const std::string& where) {
    if (!value.is_object()) {
        throw ConfigError(where, "expected an object, found " + describe_type(value));
    }
}

} // namespace

json combine_changes(const json& earlier, const json& later) {
    if (!later.is_object() || !earlier.is_object() || is_whole_definition(later) ||
        is_whole_definition(earlier)) {
        return later;
    }
    json result = earlier;
    for (const auto& item : later.items()) {
        if (result.contains(item.key()) && !item.value().is_null() &&
            !result[item.key()].is_null()) {
            result[item.key()] = combine_changes(result[item.key()], item.value());
        } else {
            result[item.key()] = item.value();
        }
    }
    return result;
}

void check_extensions(const json& extensions, const std::string& where) {
    if (!extensions.is_object()) {
        throw ConfigError(where, "expected an object of extensions, each named \"owner.name\", "
                                 "such as {\"example.viewer\": {...}}; found " +
                                     describe_type(extensions));
    }
    for (const auto& item : extensions.items()) {
        const std::string& name = item.key();
        const std::string w = join_path(where, name);
        const std::size_t dot = name.find('.');
        if (dot == std::string::npos || dot == 0 || dot + 1 == name.size()) {
            throw ConfigError(w, "an extension is named \"owner.name\", such as "
                                 "\"example.viewer\", so that the names of different tools "
                                 "cannot collide");
        }
        if (!item.value().is_object()) {
            throw ConfigError(w, "an extension is an object; found " +
                                     describe_type(item.value()));
        }
    }
}

json merge_settings(const json& base, const json& overlay) {
    if (!overlay.is_object() || !base.is_object() || is_whole_definition(overlay) ||
        is_whole_definition(base)) {
        return without_nulls(overlay);
    }
    json result = base;
    for (const auto& item : overlay.items()) {
        if (item.value().is_null()) {
            result.erase(item.key());
        } else if (result.contains(item.key())) {
            result[item.key()] = merge_settings(result[item.key()], item.value());
        } else {
            result[item.key()] = without_nulls(item.value());
        }
    }
    return result;
}

ResolvedConfig resolve_config(const json& root) {
    check_object(root, "the configuration");
    if (root.value("kind", json()) == "vehicle") {
        throw ConfigError("kind", "this is a vehicle file, which a configuration flies with "
                                  "\"vehicle\": \"<file>\"; it cannot be run on its own");
    }
    if (root.value("kind", json()) == "group") {
        throw ConfigError("kind", "this is a group file, which flukt run and Group run; it is not "
                                  "a configuration of one simulation");
    }
    if (root.contains("kind") && root.at("kind") != "configuration") {
        throw ConfigError("kind", "expected \"configuration\", or no \"kind\" (vehicle files say "
                                  "\"vehicle\", group files \"group\")");
    }
    check_keys(root,
               {"$schema", "format_version", "kind", "description", "run", "setup", "phases",
                "include", "monte_carlo", "vehicle", "extensions", "plugins"},
               "");
    if (root.contains("include")) {
        throw ConfigError("include", "includes must be expanded before resolving; use build_model");
    }
    if (root.contains("vehicle")) {
        throw ConfigError("vehicle",
                          "a vehicle file must be merged in before resolving; use build_model");
    }
    if (root.contains("extensions")) {
        check_extensions(root.at("extensions"), "extensions");
    }
    if (!root.contains("format_version")) {
        throw ConfigError("format_version", "the configuration needs \"format_version\": 1");
    }
    if (!root.at("format_version").is_number_integer() ||
        root.at("format_version").get<int>() != 1) {
        throw ConfigError("format_version", "this version of the software reads format_version 1");
    }

    ResolvedConfig out;
    if (root.contains("run")) {
        check_object(root.at("run"), "run");
        out.run = root.at("run");
    }

    const json setup = root.contains("setup") ? root.at("setup") : json::object();
    check_object(setup, "setup");
    check_keys(setup,
               {"initial_state", "trim", "stop", "variables", "vehicle", "models", "motion",
                "integrator", "record", "events", "controllers", "lua_after_step"},
               "setup");
    if (setup.contains("initial_state")) {
        check_object(setup.at("initial_state"), "setup.initial_state");
        out.initial_state = setup.at("initial_state");
    }
    if (setup.contains("trim") && !setup.at("trim").is_null()) {
        check_object(setup.at("trim"), "setup.trim");
        out.trim = setup.at("trim");
    }
    if (setup.contains("stop")) {
        out.stop = setup.at("stop");
    }
    out.setup = without_nulls(settings_of(setup));

    json phases = root.contains("phases") ? root.at("phases") : json::array();
    if (phases.is_object()) {
        throw ConfigError("phases", "changes to phases by name need a vehicle file whose profile "
                                    "has those phases; without one, give a list of phases");
    }
    if (!phases.is_array()) {
        throw ConfigError("phases", "expected a list of phases, found " + describe_type(phases));
    }
    if (phases.empty()) {
        phases.push_back(json{{"name", "main"}});
    }

    // Names and keys.
    std::map<std::string, std::size_t> index;
    for (std::size_t i = 0; i < phases.size(); ++i) {
        const std::string where = index_path("phases", i);
        const json& p = phases[i];
        check_object(p, where);
        if (p.contains("modes")) {
            throw ConfigError(join_path(where, "modes"),
                              "modes come from a vehicle file, and this configuration flies none");
        }
        check_keys(p,
                   {"name", "based_on", "until", "at_start", "lua_at_start", "lua_at_end",
                    "releases", "variables", "vehicle", "models", "motion", "integrator", "record",
                    "events", "controllers", "lua_after_step"},
                   where);
        if (!p.contains("name") || !p.at("name").is_string() ||
            p.at("name").get<std::string>().empty()) {
            throw ConfigError(where, "every phase needs a \"name\"");
        }
        const std::string name = p.at("name").get<std::string>();
        if (name == "setup" || name == "end") {
            throw ConfigError(join_path(where, "name"),
                              "\"" + name + "\" is reserved and cannot name a phase");
        }
        if (!index.emplace(name, i).second) {
            throw ConfigError(join_path(where, "name"),
                              "there is already a phase named '" + name + "'");
        }
    }

    // Inheritance, resolved recursively so that based_on may name any phase.
    std::vector<int> state(phases.size(), 0); // 0 unvisited, 1 visiting, 2 done
    out.phases.resize(phases.size());
    std::function<void(std::size_t)> resolve = [&](std::size_t i) {
        if (state[i] == 2) {
            return;
        }
        const std::string where = index_path("phases", i);
        if (state[i] == 1) {
            throw ConfigError(where,
                              "the phases inherit from each other in a circle (\"based_on\")");
        }
        state[i] = 1;
        const json& p = phases[i];
        json base;
        if (p.contains("based_on")) {
            const std::string b = get_string(p.at("based_on"), join_path(where, "based_on"));
            if (b == "setup") {
                base = out.setup;
            } else {
                const auto it = index.find(b);
                if (it == index.end()) {
                    std::vector<std::string> names{"setup"};
                    for (const auto& [n, k] : index) {
                        names.push_back(n);
                    }
                    throw ConfigError(join_path(where, "based_on"), "there is no phase named '" +
                                                                        b + "'." +
                                                                        did_you_mean(b, names));
                }
                resolve(it->second);
                base = out.phases[it->second].settings;
            }
        } else if (i == 0) {
            base = out.setup;
        } else {
            resolve(i - 1);
            base = out.phases[i - 1].settings;
        }
        ResolvedPhase& r = out.phases[i];
        r.name = p.at("name").get<std::string>();
        r.where = where;
        r.settings = merge_settings(base, settings_of(p));
        if (p.contains("until")) {
            r.until = p.at("until");
        }
        if (p.contains("at_start")) {
            r.at_start = p.at("at_start");
        }
        if (p.contains("lua_at_start")) {
            r.lua_at_start = p.at("lua_at_start");
        }
        if (p.contains("lua_at_end")) {
            r.lua_at_end = p.at("lua_at_end");
        }
        if (p.contains("releases")) {
            r.releases = p.at("releases");
        }
        state[i] = 2;
    };
    for (std::size_t i = 0; i < phases.size(); ++i) {
        resolve(i);
    }
    return out;
}

namespace {

/// Makes relative table file names in an included file relative to the main file's folder,
/// and with them the data files of models and the vehicle files of released bodies.
void rewrite_table_paths(json& node, const std::string& prefix) {
    if (node.is_object()) {
        if (node.contains("table") && node.at("table").is_string()) {
            node["table"] = resolve_path(node.at("table").get<std::string>(), prefix);
        }
        // The vehicle file of a body that a phase releases.
        if (node.contains("releases") && node.at("releases").is_array()) {
            for (json& r : node["releases"]) {
                if (r.is_object() && r.contains("vehicle") && r.at("vehicle").is_string()) {
                    r["vehicle"] = resolve_path(r.at("vehicle").get<std::string>(), prefix);
                }
            }
        }
        // The data file of a model, such as a gravity field.
        if (node.contains("type") && node.contains("coefficients") &&
            node.at("coefficients").is_string()) {
            node["coefficients"] = resolve_path(node.at("coefficients").get<std::string>(), prefix);
        }
        for (auto& item : node.items()) {
            if (item.key() != "include") {
                rewrite_table_paths(item.value(), prefix);
            }
        }
    } else if (node.is_array()) {
        for (json& item : node) {
            rewrite_table_paths(item, prefix);
        }
    }
}

/// Makes the Lua script files of an included file (run.lua.scripts) relative to the main file.
void rewrite_script_paths(json& root, const std::string& prefix) {
    if (!root.contains("run") || !root.at("run").is_object()) {
        return;
    }
    json& run = root.at("run");
    if (!run.contains("lua") || !run.at("lua").is_object() || !run.at("lua").contains("scripts")) {
        return;
    }
    json& scripts = run.at("lua").at("scripts");
    if (!scripts.is_object()) {
        return;
    }
    for (auto& item : scripts.items()) {
        if (item.value().is_string()) {
            item.value() = resolve_path(item.value().get<std::string>(), prefix);
        }
    }
}

/// Makes the vehicle file that an included file names relative to the main file. A file name
/// alone becomes {"file": ...}, so that the including file can change the profile or the
/// parameters without naming the file again.
void rewrite_vehicle_path(json& root, const std::string& prefix) {
    if (!root.contains("vehicle")) {
        return;
    }
    json& v = root.at("vehicle");
    if (v.is_string()) {
        v = json{{"file", resolve_path(v.get<std::string>(), prefix)}};
    } else if (v.is_object() && v.contains("file") && v.at("file").is_string()) {
        v["file"] = resolve_path(v.at("file").get<std::string>(), prefix);
    }
}

json expand(const json& root, const std::string& base_dir, const std::string& prefix,
            const std::string& source, const FileProvider& files, std::vector<std::string>& read,
            std::vector<std::string>& chain) {
    if (!root.is_object() || !root.contains("include")) {
        return root;
    }
    const json& inc = root.at("include");
    std::vector<std::string> names;
    const std::string where = source.empty() ? std::string("include") : source + ": include";
    if (inc.is_string()) {
        names.push_back(inc.get<std::string>());
    } else if (inc.is_array()) {
        for (std::size_t i = 0; i < inc.size(); ++i) {
            names.push_back(get_string(inc[i], index_path(where, i)));
        }
    } else {
        throw ConfigError(where, "expected a file name or a list of file names");
    }
    json merged = json::object();
    for (const std::string& name : names) {
        const std::string full = resolve_path(name, base_dir);
        if (std::find(chain.begin(), chain.end(), full) != chain.end()) {
            std::string circle;
            for (const std::string& c : chain) {
                circle += c + " -> ";
            }
            throw ConfigError(where, "the files include each other in a circle: " + circle + full);
        }
        std::string text;
        try {
            text = files.read(name, base_dir);
        } catch (const Error& e) {
            throw ConfigError(where, e.what());
        }
        json child = parse_json(text, full);
        if (!child.is_object()) {
            throw ConfigError(full, "an included file must hold a configuration object");
        }
        if (child.value("kind", json()) == "vehicle") {
            throw ConfigError(where, "'" + name + "' is a vehicle file; a configuration flies it "
                                     "with \"vehicle\": \"" + name + "\" instead of including it");
        }
        if (child.value("format_version", json()) != root.value("format_version", json())) {
            throw ConfigError(full,
                              "the included file must have the same \"format_version\" as the "
                              "file that includes it");
        }
        const std::string child_prefix = resolve_path(parent_folder(name), prefix);
        rewrite_table_paths(child, child_prefix);
        rewrite_script_paths(child, child_prefix);
        rewrite_vehicle_path(child, child_prefix);
        chain.push_back(full);
        child = expand(child, parent_folder(full), child_prefix, full, files, read, chain);
        chain.pop_back();
        read.push_back(full);
        merged = merge_settings(merged, child);
    }
    json own = root;
    own.erase("include");
    return merge_settings(merged, own);
}

} // namespace

void prefix_data_paths(json& node, const std::string& prefix) {
    rewrite_table_paths(node, prefix);
}

json expand_includes(const json& root, const std::string& base_dir, const FileProvider& files,
                     std::vector<std::string>& read) {
    std::vector<std::string> chain;
    return expand(root, base_dir, "", "", files, read, chain);
}

json ResolvedConfig::to_json() const {
    json out = json::object();
    out["format_version"] = 1;
    out["run"] = run;
    out["initial_state"] = initial_state;
    if (!trim.is_null()) {
        out["trim"] = trim;
    }
    if (!stop.is_null()) {
        out["stop"] = stop;
    }
    json list = json::array();
    for (const ResolvedPhase& p : phases) {
        json item = json::object();
        item["name"] = p.name;
        item["settings"] = p.settings;
        if (!p.until.is_null()) {
            item["until"] = p.until;
        }
        if (!p.at_start.is_null()) {
            item["at_start"] = p.at_start;
        }
        if (!p.lua_at_start.is_null()) {
            item["lua_at_start"] = p.lua_at_start;
        }
        if (!p.lua_at_end.is_null()) {
            item["lua_at_end"] = p.lua_at_end;
        }
        if (!p.releases.is_null()) {
            item["releases"] = p.releases;
        }
        list.push_back(std::move(item));
    }
    out["phases"] = std::move(list);
    if (!files.empty()) {
        out["included_files"] = files;
    }
    return out;
}

} // namespace flukt

namespace flukt {

namespace {

std::string pointer_token(std::string_view key) {
    std::string out;
    for (char c : key) {
        if (c == '~') {
            out += "~0";
        } else if (c == '/') {
            out += "~1";
        } else {
            out += c;
        }
    }
    return out;
}

/// Follows `path` (keys joined by dots, and indices in brackets) from `node`, whose pointer is
/// `pointer`, as far as the configuration holds it.
ConfigPlace follow(std::string_view path, const json& start, std::string pointer) {
    const json* node = &start;
    while (!path.empty()) {
        if (path.front() == '.') {
            path.remove_prefix(1);
            continue;
        }
        if (path.front() == '[') {
            const std::size_t close = path.find(']');
            if (close == std::string_view::npos || !node->is_array()) {
                return {pointer, false};
            }
            std::size_t index = 0;
            const std::string_view digits = path.substr(1, close - 1);
            const auto is_digit = [](char c) { return c >= '0' && c <= '9'; };
            if (digits.empty() || !std::all_of(digits.begin(), digits.end(), is_digit)) {
                return {pointer, false};
            }
            for (char c : digits) {
                index = index * 10 + static_cast<std::size_t>(c - '0');
            }
            if (index >= node->size()) {
                return {pointer, false};
            }
            pointer += "/" + std::to_string(index);
            node = &(*node)[index];
            path.remove_prefix(close + 1);
            continue;
        }
        if (!node->is_object()) {
            return {pointer, false};
        }
        // Keys may hold dots themselves ("vehicle.mass" in at_start): the longest that fits.
        const std::string* best = nullptr;
        for (const auto& item : node->items()) {
            const std::string& key = item.key();
            const bool fits = path.starts_with(key) &&
                              (path.size() == key.size() || path[key.size()] == '.' ||
                               path[key.size()] == '[');
            if (fits && (best == nullptr || key.size() > best->size())) {
                best = &key;
            }
        }
        if (best == nullptr) {
            return {pointer, false};
        }
        pointer += "/" + pointer_token(*best);
        path.remove_prefix(best->size());
        node = &node->at(*best);
    }
    return {pointer, true};
}

} // namespace

ConfigPlace place_in_configuration(std::string_view where, const json& config) {
    constexpr std::string_view phase_prefix = "phase '";
    if (!where.starts_with(phase_prefix)) {
        return follow(where, config, "");
    }
    // "phase 'NAME'" or "phase 'NAME': rest".
    const std::size_t close = where.find('\'', phase_prefix.size());
    if (close == std::string_view::npos) {
        return {"", false};
    }
    const std::string_view name = where.substr(phase_prefix.size(), close - phase_prefix.size());
    std::string_view rest = where.substr(close + 1);
    while (!rest.empty() && (rest.front() == ':' || rest.front() == ' ')) {
        rest.remove_prefix(1);
    }
    std::optional<ConfigPlace> in_phase;
    const bool has_phases =
        config.is_object() && config.contains("phases") && config.at("phases").is_array();
    if (has_phases) {
        const json& phases = config.at("phases");
        for (std::size_t i = 0; i < phases.size(); ++i) {
            if (phases[i].is_object() && phases[i].value("name", std::string()) == name) {
                in_phase = follow(rest, phases[i], "/phases/" + std::to_string(i));
                break;
            }
        }
    }
    if (in_phase && in_phase->exact) {
        return *in_phase;
    }
    // A setting the phase does not hold itself comes from setup. A configuration without phases
    // flies setup as its one phase, "main".
    if ((!rest.empty() || !has_phases) && config.is_object() && config.contains("setup")) {
        const ConfigPlace in_setup = follow(rest, config.at("setup"), "/setup");
        if (in_setup.exact || !in_phase) {
            return in_setup;
        }
    }
    return in_phase.value_or(ConfigPlace{});
}

} // namespace flukt
