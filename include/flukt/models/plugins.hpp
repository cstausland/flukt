#pragma once

// Plugins: shared libraries that add model and controller types (include/flukt/flukt_plugin.h,
// docs/plugins.md). Flukt loads a plugin only when the program asks it to: the command line's
// --plugin, flukt.load_plugin in Python, flukt_load_plugin in C, or load_plugin here.

#include <flukt/io/json.hpp>

#include <memory>
#include <string>
#include <vector>

namespace flukt {

class ModelRegistry;

/// A plugin that has been loaded.
struct PluginInfo {
    std::string name;        ///< As configurations name it in "plugins".
    std::string version;
    std::string description;
    std::string file;        ///< The library's path, as it was loaded.
    std::string sha256;      ///< Of the library's file.
    std::vector<std::string> model_types;
    std::vector<std::string> controller_types;
};

/// Loads a plugin for the rest of the process: the registries that ModelRegistry::with_builtins
/// makes from then on hold its types, and every configuration can use them. Loading the same
/// file again returns it as loaded. Throws flukt::Error if the file is not a plugin, was built
/// for a later plugin interface, fails to start, or adds a type or a name that exists already.
const PluginInfo& load_plugin(const std::string& path);

/// The plugins loaded, in the order they were loaded.
[[nodiscard]] std::vector<std::shared_ptr<const PluginInfo>> loaded_plugins();

/// Adds the types of the loaded plugins to a registry (with_builtins does).
void register_plugin_types(ModelRegistry& registry);

/// Checks that the plugins a configuration or vehicle file names (`names`, its "plugins": a
/// list of names) are in the registry. Throws ConfigError, located at `where`, naming the
/// ways to load one that is missing.
void check_plugins(const json& names, const ModelRegistry& registry, const std::string& where);

} // namespace flukt
