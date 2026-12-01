#pragma once

#include <flukt/core/block.hpp>
#include <flukt/core/variables.hpp>
#include <flukt/io/files.hpp>
#include <flukt/io/json.hpp>
#include <flukt/sim/action.hpp>
#include <flukt/sim/frames.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

struct PluginInfo;

/// The role a model plays in the simulation.
enum class ModelRole : std::uint8_t {
    force,        ///< Writes <name>.force; summed by the equations of motion. Any name.
    gravity,      ///< Writes gravity.acceleration. Must be named "gravity".
    atmosphere,   ///< Writes atmosphere.density, .pressure, .temperature, .speed_of_sound.
                  ///< Must be named "atmosphere".
    wind,         ///< Writes wind.velocity, the air's velocity relative to the ground in the
                  ///< integration frame. Must be named "wind".
    other,        ///< Outputs that other models use, such as an actuator's position. Any name.
    perturbation, ///< Writes <name>.acceleration, a gravitational acceleration (integration
                  ///< frame) added to gravity, such as a third body's. Any name.
    gust,         ///< Writes <name>.velocity and <name>.angular_velocity (integration frame):
                  ///< the motion of the air in gusts and turbulence, added to the wind. Must
                  ///< not read the body's attitude. Any name.
    magnetic,     ///< Writes magnetic.field (integration frame), .field_ned, .field_body,
                  ///< .intensity, .declination and .inclination. Must be named "magnetic".
};

std::string_view to_string(ModelRole role) noexcept;

/// A parameter of a model type. It becomes the defined variable <model>.<name>, so it can be a
/// number, an expression or a table, and phases can redefine it.
struct ParamSpec {
    std::string name;
    Shape shape = Shape::scalar;
    /// Used when the configuration does not set the parameter: a number, an expression string,
    /// or for vectors a list. Null means no default: the parameter must be set if it is used.
    json default_value;
    std::string unit;
    std::string description;
};

/// An option of a model type: a fixed choice such as the frame of a force. Options are plain
/// JSON values, not variables.
struct OptionSpec {
    std::string name;
    json default_value; ///< Null with required = true means it must be given.
    bool required = false;
    std::vector<std::string> choices; ///< If not empty, the allowed string values.
    std::string description;
};

/// An output of a model type: the computed variable <model>.<name>.
struct OutputSpec {
    std::string name;
    Shape shape = Shape::scalar;
    std::string unit;
    std::string description;
};

/// A state that a model integrates, such as an actuator's position. It becomes the stored
/// variable <model>.<name>, whose rate of change is the model's output <model>.<rate>. While
/// the model is off, the state is held.
struct StateSpec {
    std::string name;
    std::string rate; ///< The name of the output that is its rate of change.
    double initial = 0.0;
    std::string unit;
    std::string description;
};

/// What a model type sees when it creates its block for one phase.
class ModelContext {
public:
    ModelContext(std::string name, const json& options, const VariableTable& vars,
                 const FrameSetup& frames, std::string where,
                 const std::vector<std::string>& defined_params,
                 const FileProvider* files = nullptr, std::string base_dir = {})
        : name_(std::move(name)), options_(options), vars_(vars), frames_(frames),
          where_(std::move(where)), defined_(defined_params), files_(files),
          base_dir_(std::move(base_dir)) {}

    /// The content of a data file named in the configuration, such as a gravity field. Throws
    /// ConfigError, located at the model, if it cannot be read.
    std::string read_file(const std::string& path) const;
    /// Records a fact about a file read with read_file, such as the first date of predictions
    /// in it, for the provenance of results.
    void note_file(const std::string& path, const std::string& key,
                   const std::string& value) const {
        if (files_ != nullptr) {
            files_->note(path, base_dir_, key, value);
        }
    }

    const std::string& name() const noexcept { return name_; }
    const json& options() const noexcept { return options_; }
    const VariableTable& vars() const noexcept { return vars_; }
    const FrameSetup& frames() const noexcept { return frames_; }
    const std::string& where() const noexcept { return where_; }

    /// The variable of one of the model's parameters.
    VarRef param(std::string_view p) const {
        return vars_.resolve(name_ + "." + std::string(p), where_);
    }
    /// The variable of one of the model's outputs.
    VarRef output(std::string_view o) const {
        return vars_.resolve(name_ + "." + std::string(o), where_);
    }
    /// Any variable, by its full name.
    VarRef var(std::string_view full) const { return vars_.resolve(full, where_); }
    bool has_var(std::string_view full) const { return vars_.try_resolve(full).has_value(); }
    /// Whether a parameter without default is set in this phase.
    bool is_set(std::string_view p) const;

private:
    std::string name_;
    const json& options_;
    const VariableTable& vars_;
    const FrameSetup& frames_;
    std::string where_;
    const std::vector<std::string>& defined_;
    const FileProvider* files_;
    std::string base_dir_;
};

/// For a model that ejects mass through a nozzle, such as a rocket motor: the names of its
/// mass flow output and of its parameters for the nozzle's exit (empty where it has none). The
/// equations of motion use them for the terms of the changing mass.
struct NozzleSpec {
    std::string mass_flow; ///< Output: mass leaving per second.
    std::string position;  ///< Parameter: the centre of the nozzle's exit, body frame.
    std::string direction; ///< Parameter: the direction of the thrust, body frame.
    std::string exit_area; ///< Parameter: the area of the exit.
};

/// A kind of model, such as "drag_only" or "j2". Each model in a configuration names its type.
class ModelType {
public:
    virtual ~ModelType() = default;

    virtual std::string type() const = 0;
    virtual ModelRole role() const = 0;
    virtual std::string description() const = 0;
    virtual std::vector<ParamSpec> parameters(const FrameSetup& frames) const;
    virtual std::vector<OptionSpec> options() const;
    virtual std::vector<OutputSpec> outputs() const = 0;
    /// The states the model integrates, which may depend on its options. Throws ConfigError,
    /// located at `where`, for options that do not fit together.
    virtual std::vector<StateSpec> states(const json& options, const std::string& where) const;

    /// Throws ConfigError if the model cannot be used with these frames, for example J2
    /// gravity with a flat Earth.
    virtual void check(const FrameSetup& frames, const std::string& where) const;

    /// Creates the block of the model for one phase.
    virtual std::unique_ptr<Block> create(const ModelContext& ctx) const = 0;

    /// The model's nozzle, if mass leaves the vehicle through it. A nozzle counts in a phase
    /// where its position is set and the model writes its mass flow.
    virtual std::optional<NozzleSpec> nozzle() const { return std::nullopt; }
    /// The plugin the type comes from, or null for a type of Flukt or of the program.
    virtual const PluginInfo* plugin() const noexcept { return nullptr; }
};

// ---------------------------------------------------------------------------------------------
// Controllers

/// A value that a controller keeps between its runs, such as a PID controller's integral. It
/// becomes the stored variable <controller>.<name>.
struct MemorySpec {
    std::string name;
    double initial = 0.0; ///< For every component.
    std::string unit;
    std::string description;
    Shape shape = Shape::scalar;
};

/// What a controller type sees when it creates a controller for one phase.
class ControllerSetup {
public:
    ControllerSetup(std::string name, const json& options, const VariableTable& vars,
                    std::string where, const std::vector<std::string>& defined_params,
                    double period = 0.0)
        : name_(std::move(name)), options_(options), vars_(vars), where_(std::move(where)),
          defined_(defined_params), period_(period) {}

    const std::string& name() const noexcept { return name_; }
    const json& options() const noexcept { return options_; }
    const VariableTable& vars() const noexcept { return vars_; }
    const std::string& where() const noexcept { return where_; }
    /// The time between the controller's runs, from its "rate" or "period".
    double period() const noexcept { return period_; }

    /// The variable of one of the controller's parameters. Throws ConfigError if it has no
    /// definition and no default here; check optional ones with is_set first.
    VarRef param(std::string_view p) const;
    /// The stored variable of one of the controller's memory values.
    VarRef memory(std::string_view m) const {
        return vars_.resolve(name_ + "." + std::string(m), where_);
    }
    /// Any variable, by its full name.
    VarRef var(std::string_view full) const { return vars_.resolve(full, where_); }
    /// A stored scalar variable (or component) named by an option, which the controller assigns.
    /// Throws ConfigError if there is no such variable or it cannot be assigned.
    VarRef assigned(std::string_view option) const;
    /// Whether a parameter without default is set in this phase.
    bool is_set(std::string_view p) const;

private:
    std::string name_;
    const json& options_;
    const VariableTable& vars_;
    std::string where_;
    const std::vector<std::string>& defined_;
    double period_ = 0.0;
};

/// A controller: it runs at chosen times, reads any variable and assigns stored variables, whose
/// values then hold until it runs again. It is shared by all runs, so anything it must remember
/// belongs in its memory variables.
class Controller {
public:
    virtual ~Controller() = default;
    /// Runs the controller. Returns the time until it runs next, or NaN to keep its schedule.
    /// May throw flukt::Error; the run then fails.
    virtual double run(ActionContext& context) const = 0;
};

/// A kind of controller, such as "pid". Each controller in a configuration names its type, or
/// is a Lua function or a callback instead.
class ControllerType {
public:
    virtual ~ControllerType() = default;

    virtual std::string type() const = 0;
    virtual std::string description() const = 0;
    /// Parameters: defined variables <controller>.<name>, read when the controller runs.
    virtual std::vector<ParamSpec> parameters() const;
    /// Options: fixed values, such as the name of the variable the controller assigns.
    virtual std::vector<OptionSpec> options() const;
    virtual std::vector<MemorySpec> memory() const;

    /// Creates the controller for one phase.
    virtual std::unique_ptr<Controller> create(const ControllerSetup& setup) const = 0;
    /// The plugin the type comes from, or null for a type of Flukt or of the program.
    virtual const PluginInfo* plugin() const noexcept { return nullptr; }
};

// ---------------------------------------------------------------------------------------------

/// The model and controller types a simulation can use, by type name.
class ModelRegistry {
public:
    /// A registry with all built-in model and controller types.
    static std::shared_ptr<ModelRegistry> with_builtins();

    /// Adds a type. Throws std::invalid_argument if its name is taken.
    void add(std::shared_ptr<const ModelType> type);
    void add(std::shared_ptr<const ControllerType> type);
    const ModelType* find(std::string_view type) const;
    const ControllerType* find_controller(std::string_view type) const;
    std::vector<std::string> types() const;
    std::vector<std::string> controller_types() const;
    /// Records a plugin whose types the registry holds (plugins.hpp).
    void add_plugin(std::shared_ptr<const PluginInfo> plugin);
    /// The plugins whose types the registry holds.
    const std::vector<std::shared_ptr<const PluginInfo>>& plugins() const noexcept {
        return plugins_;
    }

private:
    std::map<std::string, std::shared_ptr<const ModelType>, std::less<>> types_;
    std::map<std::string, std::shared_ptr<const ControllerType>, std::less<>> controllers_;
    std::vector<std::shared_ptr<const PluginInfo>> plugins_;
};

/// Registers every built-in model and controller type (with_builtins adds the types of the
/// loaded plugins too).
void register_builtin_types(ModelRegistry& registry);

/// Registers the built-in model types.
void register_builtin_models(ModelRegistry& registry);

/// Registers the built-in model types for six degrees of freedom and wind.
void register_6dof_models(ModelRegistry& registry);

/// Registers the built-in model types for control (actuators) and the built-in controller types.
void register_control_models(ModelRegistry& registry);

/// Registers the models for orbits: third bodies, gravity gradient, radiation pressure,
/// spherical harmonics.
void register_orbital_models(ModelRegistry& registry);

/// Registers the models for aircraft: general aerodynamic coefficients.
void register_aircraft_models(ModelRegistry& registry);

/// Registers the atmospheres that follow the Sun's activity: NRLMSISE-00.
void register_thermosphere_models(ModelRegistry& registry);

/// Registers the tides of the Earth's gravity field: solid Earth and ocean tides.
void register_tide_models(ModelRegistry& registry);

/// Registers turbulence and discrete gusts.
void register_turbulence_models(ModelRegistry& registry);

/// Registers the sensors: IMU, GNSS receiver, barometric altimeter and star tracker.
void register_sensor_models(ModelRegistry& registry);

/// Registers the magnetic field (IGRF, WMM, a dipole) and the torque on a magnetic dipole.
void register_magnetic_models(ModelRegistry& registry);

/// Registers flat plates: radiation pressure, the Earth's albedo and infrared, and drag.
void register_plate_models(ModelRegistry& registry);

/// Registers reaction and momentum wheels.
void register_wheel_models(ModelRegistry& registry);
void register_tle_models(ModelRegistry& registry);
void register_entry_models(ModelRegistry& registry);

/// Registers the models of the fluid the vehicle displaces: added mass and buoyancy.
void register_fluid_models(ModelRegistry& registry);

/// Registers the models of contact with the ground: landing gear and skids.
void register_ground_models(ModelRegistry& registry);

/// Registers propellers.
void register_propeller_models(ModelRegistry& registry);

/// Registers parachutes.
void register_parachute_models(ModelRegistry& registry);

} // namespace flukt
