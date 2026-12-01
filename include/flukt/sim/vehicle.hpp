#pragma once

// Vehicle files: one flying object described apart from the scenarios that fly it
// (docs/vehicles.md). A configuration names its vehicle file under "vehicle"; setting the
// configuration up merges the vehicle in by the rules of vehicle files.

#include <flukt/io/json.hpp>
#include <flukt/sim/config.hpp>
#include <flukt/sim/model.hpp>

#include <optional>
#include <set>
#include <string>
#include <vector>

namespace flukt {

class FileProvider;
class ModelRegistry;

/// A configuration made ready for resolving: its includes merged, and the vehicle file it
/// names, if any, merged in.
struct PreparedConfig {
    json config;
    /// Configuration files read: the included files, the vehicle file and its included files.
    std::vector<std::string> files;
    std::optional<VehicleInterface> vehicle;
    /// The names the vehicle file defines (variables, models, controllers, events) and the
    /// profile it flies, to say where a problem found later lies.
    std::set<std::string> vehicle_names;
    std::string profile;
};

/// Merges the includes of a configuration and the vehicle file it names. Throws ConfigError
/// for anything that breaks the rules of vehicle files.
PreparedConfig prepare_configuration(const json& config, const std::string& base_dir,
                                     const FileProvider& files, const ModelRegistry& registry);

/// Reads a vehicle file (`path` relative to `base_dir`) and checks it as far as it can be
/// checked without a scenario. Returns what a tool needs to offer the vehicle: its description,
/// parameters (with their values), inputs, outputs, modes, profiles with the names of their
/// phases, and extensions, with the file's SHA-256. Throws ConfigError if the file is wrong.
json read_vehicle(const std::string& path, const std::string& base_dir, const FileProvider& files,
                  const ModelRegistry& registry);

/// The same, from the disk and with the built-in model types.
json read_vehicle(const std::string& path);

/// Checks a vehicle file and sets up each of its check cases (the scenarios in "checks"); with
/// `run`, also runs them and compares each with its reference within the tolerances. Returns
/// {"vehicle": what read_vehicle returns, "checks": [{"name", "ran", "passed", "message" (if
/// it failed for another reason than a difference), "rows", "largest_differences": [{"column",
/// "time", "value", "reference", "difference", "allowed"}]}], "passed"}. Throws ConfigError if
/// the vehicle file itself is wrong; a check case that cannot be set up or run fails with its
/// message. `options.files` serves the files (the disk if null).
json check_vehicle(const std::string& path, bool run, const std::string& base_dir = {},
                   const SetupOptions& options = {});

} // namespace flukt
