#include <flukt/core/error.hpp>
#include <flukt/models/plugins.hpp>
#include <flukt/models/registry.hpp>

#include <algorithm>
#include <stdexcept>

namespace flukt {

std::string_view to_string(ModelRole role) noexcept {
    switch (role) {
    case ModelRole::force:
        return "force";
    case ModelRole::gravity:
        return "gravity";
    case ModelRole::atmosphere:
        return "atmosphere";
    case ModelRole::wind:
        return "wind";
    case ModelRole::other:
        return "other";
    case ModelRole::perturbation:
        return "perturbation";
    case ModelRole::gust:
        return "gust";
    case ModelRole::magnetic:
        return "magnetic";
    }
    return "force";
}

std::string ModelContext::read_file(const std::string& path) const {
    if (files_ == nullptr) {
        throw ConfigError(where_, "files cannot be read here");
    }
    try {
        return files_->read(path, base_dir_);
    } catch (const ConfigError&) {
        throw;
    } catch (const Error& e) {
        throw ConfigError(where_, e.what());
    }
}

bool ModelContext::is_set(std::string_view p) const {
    return std::find(defined_.begin(), defined_.end(), p) != defined_.end();
}

std::vector<ParamSpec> ModelType::parameters(const FrameSetup&) const {
    return {};
}

std::vector<OptionSpec> ModelType::options() const {
    return {};
}

std::vector<StateSpec> ModelType::states(const json&, const std::string&) const {
    return {};
}

void ModelType::check(const FrameSetup&, const std::string&) const {}

std::vector<ParamSpec> ControllerType::parameters() const {
    return {};
}

std::vector<OptionSpec> ControllerType::options() const {
    return {};
}

std::vector<MemorySpec> ControllerType::memory() const {
    return {};
}

VarRef ControllerSetup::param(std::string_view p) const {
    if (!is_set(p)) {
        throw ConfigError(where_, "needs \"" + std::string(p) + "\"");
    }
    return vars_.resolve(name_ + "." + std::string(p), where_);
}

bool ControllerSetup::is_set(std::string_view p) const {
    return std::find(defined_.begin(), defined_.end(), p) != defined_.end();
}

VarRef ControllerSetup::assigned(std::string_view option) const {
    const std::string where = where_ + "." + std::string(option);
    const json& o = options_.at(std::string(option));
    if (!o.is_string()) {
        throw ConfigError(where, "expected the name of a stored variable");
    }
    const VarRef r = vars_.resolve(o.get<std::string>(), where);
    if (vars_[r.variable].origin != Origin::stored || r.size != 1) {
        throw ConfigError(where, "'" + o.get<std::string>() +
                                     "' must be a stored variable ({\"initial\": ...}) holding one "
                                     "number, or one component of a stored vector");
    }
    return r;
}

void register_builtin_types(ModelRegistry& registry) {
    register_builtin_models(registry);
    register_6dof_models(registry);
    register_control_models(registry);
    register_orbital_models(registry);
    register_aircraft_models(registry);
    register_thermosphere_models(registry);
    register_tide_models(registry);
    register_turbulence_models(registry);
    register_sensor_models(registry);
    register_fluid_models(registry);
    register_ground_models(registry);
    register_propeller_models(registry);
    register_parachute_models(registry);
    register_magnetic_models(registry);
    register_plate_models(registry);
    register_wheel_models(registry);
    register_tle_models(registry);
    register_entry_models(registry);
}

std::shared_ptr<ModelRegistry> ModelRegistry::with_builtins() {
    auto r = std::make_shared<ModelRegistry>();
    register_builtin_types(*r);
    register_plugin_types(*r);
    return r;
}

void ModelRegistry::add_plugin(std::shared_ptr<const PluginInfo> plugin) {
    plugins_.push_back(std::move(plugin));
}

void ModelRegistry::add(std::shared_ptr<const ModelType> type) {
    const std::string name = type->type();
    if (types_.contains(name)) {
        throw std::invalid_argument("a model type named '" + name + "' is already registered");
    }
    types_.emplace(name, std::move(type));
}

void ModelRegistry::add(std::shared_ptr<const ControllerType> type) {
    const std::string name = type->type();
    if (controllers_.contains(name)) {
        throw std::invalid_argument("a controller type named '" + name + "' is already registered");
    }
    controllers_.emplace(name, std::move(type));
}

const ControllerType* ModelRegistry::find_controller(std::string_view type) const {
    const auto it = controllers_.find(type);
    return it == controllers_.end() ? nullptr : it->second.get();
}

std::vector<std::string> ModelRegistry::controller_types() const {
    std::vector<std::string> out;
    for (const auto& [name, t] : controllers_) {
        out.push_back(name);
    }
    return out;
}

const ModelType* ModelRegistry::find(std::string_view type) const {
    const auto it = types_.find(type);
    return it == types_.end() ? nullptr : it->second.get();
}

std::vector<std::string> ModelRegistry::types() const {
    std::vector<std::string> out;
    for (const auto& [name, t] : types_) {
        out.push_back(name);
    }
    return out;
}

} // namespace flukt
