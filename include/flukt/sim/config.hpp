#pragma once

#include <flukt/io/json.hpp>

#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace flukt {

/// What a configuration's vehicle file offers the scenario, and what the record of results
/// says about it (docs/vehicles.md).
struct VehicleInterface {
    /// A value the scenario may set: a stored variable of the vehicle.
    struct Parameter {
        std::string name;
        std::string unit;
        std::string description;
        double min = -std::numeric_limits<double>::infinity(); ///< Where the vehicle is valid.
        double max = std::numeric_limits<double>::infinity();
    };
    /// A signal the scenario defines: a variable of the vehicle.
    struct Input {
        std::string name;
        std::string unit;
        std::string description;
    };
    /// The file as named, its name, version and SHA-256, the profile flown (null if the
    /// scenario gives its own phases) and the values of the parameters.
    json record = json::object();
    std::vector<Parameter> parameters;
    std::vector<Input> inputs;
    std::vector<std::pair<std::string, std::string>> outputs; ///< Names and descriptions.
    /// A range of a variable where the vehicle's data are valid.
    struct Limit {
        std::string variable;
        double min = -std::numeric_limits<double>::infinity();
        double max = std::numeric_limits<double>::infinity();
    };
    /// Where the vehicle's data are valid; leaving it is logged, or ends the run if
    /// `stop_outside_envelope`.
    std::vector<Limit> envelope;
    bool stop_outside_envelope = false;
};

/// One phase with all its settings worked out: its base's settings with its own changes on top.
struct ResolvedPhase {
    std::string name;
    json settings;     ///< variables, vehicle, models, motion, integrator, record, ...
    json until;        ///< The end conditions as written, or null.
    json at_start;     ///< One-time assignments when the phase begins, or null.
    json lua_at_start; ///< A Lua function called when the phase begins, or null.
    json lua_at_end;   ///< A Lua function called when the phase ends by its own condition, or null.
    json releases;     ///< Bodies that leave the vehicle as the phase begins, or null.
    std::string where;
};

/// A configuration with inheritance resolved. Each phase holds its complete settings.
struct ResolvedConfig {
    json run = json::object();
    json initial_state = json::object();
    json trim; ///< setup.trim, or null.
    json stop;
    json setup = json::object(); ///< The settings of setup (without initial_state, trim and stop).
    std::vector<ResolvedPhase> phases;
    std::vector<std::string> files; ///< Configuration files read, the main file first.
    /// The vehicle file the configuration flies, if it names one.
    std::optional<VehicleInterface> vehicle;

    /// The resolved configuration as strict JSON, for inspection and for traceable outputs.
    json to_json() const;
};

/// Merges `overlay` onto `base` by the inheritance rules: objects are merged key by key, a
/// null value removes the key (back to the default), and everything else, including lists and
/// table definitions, replaces the base value whole.
json merge_settings(const json& base, const json& overlay);

/// Combines two sets of changes into one, `later` after `earlier`, by the same rules as
/// merge_settings, except that a null is kept: it still removes the key from whatever the
/// combined changes are later merged onto.
json combine_changes(const json& earlier, const json& later);

/// Makes the relative file names of tables and data files in `node` relative to another folder
/// by putting `prefix` (that folder's path to theirs) in front.
void prefix_data_paths(json& node, const std::string& prefix);

/// Checks the "extensions" of a configuration or a vehicle file: an object of objects, each
/// named "owner.name". Flukt reads nothing inside them.
void check_extensions(const json& extensions, const std::string& where);

class FileProvider;

/// Expands "include" at the top level of a configuration: each included file (read through
/// `files`, relative to `base_dir`) is merged in order, and the configuration itself on top.
/// Relative table file names in included files are rewritten to stay correct. Throws
/// ConfigError for cycles, unreadable files and differing format versions. `read` collects the
/// files that were read.
json expand_includes(const json& root, const std::string& base_dir, const FileProvider& files,
                     std::vector<std::string>& read);

/// Validates the layout of a configuration and resolves the inheritance between setup and the
/// phases. Throws ConfigError for unknown keys, missing names, inheritance cycles and features
/// that are not available yet.
ResolvedConfig resolve_config(const json& root);

/// Where a place that a ConfigError names (its `where()`) is in a configuration as written.
struct ConfigPlace {
    /// A JSON pointer (RFC 6901), such as "/setup/models/drag/cd": the whole place, or as much
    /// of it as the configuration holds. "" is the whole configuration.
    std::string pointer;
    /// Whether the configuration holds the whole place. It may not when the value comes from an
    /// included file or a vehicle file, or when a phase inherits it.
    bool exact = false;
};

/// Finds the place `where` (as a ConfigError gives it: "setup.models.drag.cd", "phases[2].until",
/// "phase 'coast': models.drag") in `config`, the configuration as written, before includes are
/// expanded. A phase named in the place is looked for among the configuration's phases, and a
/// setting that a phase does not hold itself in its setup. Keys may contain dots
/// ("at_start.vehicle.mass"): the longest key that fits is taken.
ConfigPlace place_in_configuration(std::string_view where, const json& config);

} // namespace flukt
