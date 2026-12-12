#pragma once

#include <flukt/core/block.hpp>
#include <flukt/core/error.hpp>
#include <flukt/core/expression.hpp>
#include <flukt/core/units.hpp>
#include <flukt/core/variables.hpp>
#include <flukt/integrators/runge_kutta.hpp>
#include <flukt/io/json.hpp>
#include <flukt/script/lua.hpp>
#include <flukt/sim/callbacks.hpp>
#include <flukt/sim/frames.hpp>

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace flukt {

class FileProvider;
class ModelRegistry;

/// A variable that the integrator integrates.
struct StateEntry {
    int variable = -1;
    int offset = -1;
    int size = 0;
};

/// An end condition of a phase, or a stop condition of the run.
struct EndCondition {
    Condition condition;
    int next = -1;     ///< The phase to continue with; -1 ends the run.
    std::string where; ///< The place in the configuration.
    /// For conditions such as "phase.time >= 6": the time at which they become true, so that
    /// the integrator can stop exactly there.
    bool has_time = false;
    bool phase_relative = false;
    double time = 0.0;
};

/// A one-time assignment to a stored variable: from at_start or from an event.
struct Assignment {
    std::vector<int> slots;         ///< One per component.
    std::vector<Expression> values; ///< One per component.
    std::string where;
};

/// An event: a condition that triggers one-time assignments without ending the phase.
struct EventSpec {
    std::string name;
    EndCondition when; ///< `next` is unused.
    std::vector<Assignment> set;
    int lua = -1; ///< A Lua function called after the assignments, or -1.
    /// What the log says, if not "event '<name>': <condition>"; used by the vehicle's envelope.
    std::string message;
    bool ends_run = false;     ///< The run ends where it fires.
    bool fires_at_start = false; ///< Also fires if the condition holds when the run starts.
};

/// A body that leaves the vehicle as a phase begins (a spent stage, a fairing, a released
/// satellite), recorded for a run of its own: its state, from the values just before the phase.
struct ReleaseSpec {
    std::string name;
    std::string vehicle; ///< Its vehicle file, as named (relative to the configuration's folder).
    std::string profile;
    /// Its centre of mass, body frame, from the vehicle's reference point; unless
    /// `at_center_of_mass`, where it is the vehicle's.
    std::array<Expression, 3> position;
    bool at_center_of_mass = true;
    std::vector<std::pair<std::string, Expression>> parameters;
    std::string where;
};

class Controller;

/// A controller as it runs in one phase.
struct ControllerProgram {
    int id = -1; ///< Index into Model::controller_names; the schedule is kept per id.
    std::string name;
    double period = 0.0; ///< Time between runs, unless the controller asks otherwise.
    std::shared_ptr<const Controller> controller; ///< A typed or callback controller, or null.
    int lua = -1;                                 ///< A Lua function, or -1.
};

/// How the motion is constrained in a phase.
enum class MotionKind {
    free, ///< Translation integrated freely (three degrees of freedom).
    rail, ///< Along the launch direction, fixed to the central body; no sliding backwards.
    held  ///< Fixed to the central body.
};

struct RecorderPhase {
    bool active = false;
    double interval = 0.0; ///< 0 records every accepted step.
};

struct RecorderSpec {
    std::string name;
    std::vector<int> slots; ///< One value slot per column.
    std::vector<std::string> columns;
    std::vector<std::string> units; ///< The units recorded in: the variable's, or "units".
    /// Per column: from the variable's unit to the unit recorded in.
    std::vector<Conversion> conversions;
    std::string file; ///< File to write (its extension names the format), or empty.
    std::vector<RecorderPhase> phases;
};

/// What one phase evaluates and how it ends.
struct PhaseProgram {
    std::string name;
    std::vector<const Block*> derivative; ///< Evaluated at every integrator stage.
    std::vector<const Block*> output;     ///< Evaluated at accepted points only.
    /// Blocks that nothing in the run needs, evaluated once after each public call so that
    /// every variable can be read.
    std::vector<const Block*> extra;
    /// Blocks whose inputs are all constant in this phase, evaluated once when it starts.
    std::vector<const Block*> entry;
    /// Per value slot: 1 if the slot has a value in this phase.
    std::vector<char> available;
    std::vector<std::pair<int, double>> constants; ///< Written when the phase starts.
    std::vector<int> zero_slots;                   ///< Outputs of models that are off, set to zero.
    std::vector<int> rate_offsets; ///< Per state entry: its rate's first slot, or -1 for zero.
    std::vector<EndCondition> ends;
    std::vector<Assignment> at_start;
    std::vector<ReleaseSpec> releases; ///< Recorded as the phase begins, before at_start.
    std::vector<EventSpec> events;
    /// Lua functions: when the phase begins, when it ends by its own condition, and after each
    /// step. -1 for none.
    int lua_at_start = -1;
    int lua_at_end = -1;
    int lua_after_step = -1;
    std::vector<ControllerProgram> controllers; ///< In order of name.
    MotionKind motion = MotionKind::free;
    bool rotation = false; ///< Six degrees of freedom: the attitude is integrated.
    /// Times at which a derivative has a kink, where the integrator stops exactly: sorted,
    /// absolute and relative to the start of the phase.
    std::vector<double> breakpoints_absolute;
    std::vector<double> breakpoints_relative;
    /// Slots of the kink indicators of the derivative blocks (Block::kinks): where one changes
    /// sign, the integrator stops exactly.
    std::vector<int> kinks;
    IntegratorSettings integrator;
    /// Tolerances per state element, if any state has its own; otherwise empty, and the
    /// integrator's scalar tolerances apply to all.
    std::vector<double> atol, rtol;
    const ButcherTableau* method = nullptr;
};

/// Everything setup produces. Immutable afterwards, and shared by all simulations made from it.
struct Model {
    VariableTable vars;
    std::vector<std::unique_ptr<Block>> blocks;
    int cache_size = 0;
    int memory_size = 0; ///< Doubles of per-run block memory.
    FrameSetup frames;
    std::vector<StateEntry> states;
    int state_size = 0;
    std::vector<std::pair<int, double>> initial_values; ///< Slot and value at the start.
    std::vector<PhaseProgram> phases;
    std::vector<EndCondition> stops;
    std::vector<RecorderSpec> recorders;
    long long max_steps = 10'000'000;
    bool can_end = false; ///< Whether run() can finish by itself.
    int time_slot = -1;
    int phase_time_slot = -1;
    int attitude_index = -1; ///< Where the quaternion is in the state vector, or -1.
    json resolved;           ///< The resolved configuration, as written to outputs.
    /// What the results are traced to: {"software": {name, version, revision, erfa, lua},
    /// "configuration_sha256", "files": [{file, bytes, sha256, ...}], "vehicle": {file, name,
    /// version, sha256, profile, parameters}}. Also in `resolved`.
    json provenance;
    /// What setup found allowed but probably not meant, such as an angle that looks like
    /// degrees where radians are expected. Each once, in the order found.
    std::vector<Warning> warnings;
    /// A parameter of the vehicle file with the range where the vehicle is valid: checked
    /// whenever a run starts, after its starting values are set.
    struct ParameterRange {
        std::string name;
        std::string unit;
        int slot = 0;
        double min = 0.0;
        double max = 0.0;
    };
    std::vector<ParameterRange> parameter_ranges;
    /// setup.initial_state, evaluated when a run starts. Its numbers may be expressions of
    /// stored variables, compiled here by their place in the configuration.
    json initial_state = json::object();
    std::map<std::string, Expression> initial_expressions;
    /// When the initial state uses no stored variables, it is computed once, here: the slots
    /// and values of the state, as `initial_state_fixed` says.
    std::vector<std::pair<int, double>> initial_state_values;
    bool initial_state_fixed = false;
    /// setup.trim: stored variables that each run adjusts at its start until chosen variables are
    /// zero there, such as elevator, throttle and pitch for level flight.
    struct Trim {
        std::vector<int> adjust; ///< Slots of the stored scalars that are adjusted.
        std::vector<std::string> adjust_names;
        std::vector<int> zero; ///< Slots of the scalars (or components) that must be zero.
        std::vector<std::string> zero_names;
        double tolerance = 1e-10; ///< Largest |value| accepted for each, in its own unit.
        int max_iterations = 50;
    };
    std::optional<Trim> trim;
    /// run.sensitivities: the parameters whose sensitivities each run carries from its start,
    /// with the state transition matrix; none if the run does not carry them.
    std::optional<std::vector<std::string>> sensitivities;
    /// The Lua scripts and functions, or null if the model uses no Lua.
    std::shared_ptr<const LuaSetup> lua;
    /// The names of all controllers, in any phase.
    std::vector<std::string> controller_names;
    /// Per variable: why it can never have a value (for example latitude on a flat Earth), or
    /// an empty string.
    std::vector<std::string> unavailable_reason;

    /// The index of a phase, or -1.
    int phase_index(std::string_view name) const;
    /// Column names for a list of variables: one per component, such as "state.position.x".
    /// Throws flukt::Error for unknown names.
    std::vector<std::string> column_names(const std::vector<std::string>& names) const;
    /// The units of those columns (empty for none), in the same order.
    std::vector<std::string> column_units(const std::vector<std::string>& names) const;
    /// The slot of a variable that a run can start from another value: a stored scalar, or
    /// one component of a stored vector, that is not part of the state. Throws flukt::Error
    /// otherwise.
    int start_slot(std::string_view name) const;
};

/// What setup needs besides the configuration.
struct SetupOptions {
    /// The model types to use. Null means the built-in types.
    std::shared_ptr<const ModelRegistry> registry{};
    /// Where table files are read from. Null means the disk.
    std::shared_ptr<const FileProvider> files{};
    /// Functions of the host program for {"callback": name} in the configuration, or null.
    std::shared_ptr<const Callbacks> callbacks{};
    /// Stored variables of the configuration that the host gives at every moment instead (a
    /// group's continuous links): each becomes a definition whose value the simulation's
    /// ExternalInputs give, input i for the i-th name.
    std::vector<std::string> external_inputs{};
    /// The Lua libraries that reach outside the simulation (io, os, package and debug) that the
    /// configuration may open under run.lua.libraries. Unset allows them all; a host that runs
    /// configurations it did not write lists the ones it allows, often none (flukt --confine).
    std::optional<std::vector<std::string>> allowed_lua_libraries{};
};

/// The reserved groups of names: the built-in variables' and the world's models' groups, and
/// "flukt" for groups to come. A configuration cannot define a variable in them (such as
/// `geo.x`), nor give a model or controller one of these names; every 1.x version adds built-in
/// variables only to these groups.
[[nodiscard]] std::span<const std::string_view> reserved_name_groups() noexcept;

/// Builds a model from a configuration tree. `base_dir` is the folder that relative file
/// names in the configuration refer to. Throws ConfigError for any problem in the
/// configuration.
[[nodiscard]] std::shared_ptr<const Model> build_model(const json& config, const std::string& base_dir = {},
                                         const SetupOptions& options = {});

} // namespace flukt
