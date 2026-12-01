#pragma once

#include <flukt/io/tables.hpp>
#include <flukt/core/block.hpp>
#include <flukt/integrators/runge_kutta.hpp>
#include <flukt/io/json.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/sim/analysis.hpp>
#include <flukt/sim/model.hpp>

#include <initializer_list>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// Where a simulation stands.
struct RunStatus {
    enum class Code { running, finished, failed };
    Code code = Code::running;
    std::string message; ///< Why it finished or failed.

    bool running() const noexcept { return code == Code::running; }
    bool finished() const noexcept { return code == Code::finished; }
    bool failed() const noexcept { return code == Code::failed; }
};

/// One entry of the event log: a phase change, a stop, the start or the end.
struct LogEntry {
    double time = 0.0;
    std::string phase;
    std::string text;
    /// The snapshot variables at that moment (see set_snapshot_variables), flattened.
    std::vector<double> values;
};

/// The rows written by one recorder, stored column by column.
struct Recording {
    std::string name;
    std::vector<std::string> columns;
    std::vector<std::string> units;
    std::vector<std::vector<double>> data; ///< One vector per column.

    std::size_t rows() const noexcept { return data.empty() ? 0 : data.front().size(); }
    /// The values of one column. Throws flukt::Error if there is no such column.
    const std::vector<double>& column(std::string_view name) const;
};

struct RunStatistics {
    long long steps = 0;
    long long rejected_steps = 0;
    long long evaluations = 0;
};

/// One simulation run of a model.
///
/// Copying a simulation copies its run state and shares the model, so a copy can continue on
/// its own. Every public function leaves the variable values consistent with the current time.
class Simulation : private OdeSystem, private ActionHost {
public:
    explicit Simulation(std::shared_ptr<const Model> model);
    /// A new simulation whose external inputs (SetupOptions::external_inputs) `inputs` gives from
    /// the start (see set_external_inputs).
    Simulation(std::shared_ptr<const Model> model, const ExternalInputs* inputs);

    /// A simulation whose stored variables start from other values than the configuration's
    /// "initial", for example the dispersed values of one Monte Carlo run. The initial state is
    /// computed from these values. Throws flukt::Error for names that are not stored variables.
    Simulation(std::shared_ptr<const Model> model,
               const std::vector<std::pair<std::string, double>>& start_values,
               const ExternalInputs* inputs = nullptr);

    /// Reads a configuration file (JSON with comments allowed) and sets up a simulation.
    /// Throws ConfigError for problems in the configuration.
    [[nodiscard]] static Simulation from_file(const std::string& path, const SetupOptions& options = {});
    /// Sets up a simulation from configuration text. Relative file names refer to `base_dir`.
    [[nodiscard]] static Simulation from_text(std::string_view text, const std::string& base_dir = {},
                                const SetupOptions& options = {});
    /// Sets up a simulation from a configuration tree.
    [[nodiscard]] static Simulation from_config(const json& config, const std::string& base_dir = {},
                                  const SetupOptions& options = {});

    Simulation(const Simulation&) = default;
    Simulation& operator=(const Simulation&) = default;
    Simulation(Simulation&&) noexcept = default;
    Simulation& operator=(Simulation&&) noexcept = default;
    ~Simulation() override = default;

    /// Returns to the initial state and enters the first phase, discarding recordings and the
    /// event log. The constructor calls it, so a new simulation is ready at time zero.
    void initialize();

    /// Runs until a stop condition or the end of the last phase. Throws flukt::Error if the
    /// configuration has no way to end.
    const RunStatus& run();
    /// Runs until time `t`, landing on it exactly, unless the run ends earlier.
    const RunStatus& advance_to(double t);
    const RunStatus& advance_by(double dt);
    /// Takes one accepted integrator step.
    const RunStatus& step();

    [[nodiscard]] double time() const noexcept;
    /// The name of the current phase.
    const std::string& phase() const;
    const RunStatus& status() const noexcept { return status_; }

    /// Resolves a variable name once, for fast repeated get().
    [[nodiscard]] VarRef var(std::string_view name) const;
    /// The value of a scalar variable or component. Throws flukt::Error for unknown names and
    /// for vectors (use get_values).
    [[nodiscard]] double get(std::string_view name) const;
    [[nodiscard]] double get(const VarRef& ref) const { return values_[static_cast<std::size_t>(ref.offset)]; }
    /// All values of a variable: one for a scalar, three for a vector, and so on.
    [[nodiscard]] std::vector<double> get_values(std::string_view name) const;
    /// The values of all variables at the current time, at the offsets of model().vars.
    [[nodiscard]] std::span<const double> values() const noexcept { return values_; }

    /// Assigns a stored variable (or one component) between steps. Changing a defined variable
    /// is an error: change the configuration instead, or declare the variable as stored.
    void set(std::string_view name, double value);
    void set_values(std::string_view name, std::span<const double> values);
    void set_values(std::string_view name, std::initializer_list<double> values) {
        set_values(name, std::span<const double>(values.begin(), values.size()));
    }

    [[nodiscard]] Simulation clone() const { return *this; }

    // -- For groups (groups.md) ---------------------------------------------------------------

    /// What the host gives the simulation at any moment: the model's external inputs
    /// (SetupOptions::external_inputs) ask it. The host keeps it alive while the simulation
    /// uses it; a copy of the simulation uses the same until told otherwise. The values are
    /// evaluated anew with it.
    void set_external_inputs(const ExternalInputs* inputs);
    /// Keeps each accepted step from now on, or stops keeping them, so that values_at() gives
    /// the values at any moment since. forget_kept_steps() drops the steps kept so far.
    void keep_steps(bool keep);
    void forget_kept_steps() noexcept { kept_.clear(); }
    /// The values of all variables at time t, as they were then, at the offsets of model().vars,
    /// from the kept steps, without changing the run: at a jump, those just after it. At or
    /// after the current time, the current values. Throws flukt::Error for a time before the
    /// kept steps.
    void values_at(double t, std::span<double> out);
    /// The earliest time values_at() can give: the start of the first kept step, or now.
    [[nodiscard]] double kept_from() const noexcept;

    /// A moment of the run to return to: its state without the recordings, log and Lua state,
    /// which return_to() cuts back or keeps instead.
    struct Checkpoint {
        std::shared_ptr<const Simulation> copy;
        std::vector<std::size_t> rows; ///< Rows of each recorder then.
        std::size_t log_entries = 0;
    };
    /// The run as it is now, to return to.
    [[nodiscard]] Checkpoint checkpoint();
    /// Returns to a checkpoint of this run: the run continues from that moment as it would
    /// have, with the rows recorded and entries logged since removed. The Lua state is not
    /// returned: values kept in Lua globals stay as they are, as in a copy they would start
    /// afresh.
    void return_to(const Checkpoint& checkpoint);

    // -- For optimisers and other tools ----------------------------------------------------

    /// The names of the integrated state components, such as "state.position.x", in the order
    /// of state() and derivative().
    [[nodiscard]] std::vector<std::string> state_names() const;
    /// The integrated state at the current time.
    [[nodiscard]] std::vector<double> state() const;
    /// Replaces the integrated state at the current time, as one assignment.
    void set_state(std::span<const double> y);
    void set_state(std::initializer_list<double> y) {
        set_state(std::span<const double>(y.begin(), y.size()));
    }
    /// The time derivative of the integrated state at the current point.
    [[nodiscard]] std::vector<double> derivative();
    /// The time derivative at another state and time, in the current phase. The simulation
    /// itself is not changed.
    [[nodiscard]] std::vector<double> derivative(double t, std::span<const double> y);
    /// Continues from time `t` in the named phase, with the current stored values (assign the
    /// state first with set_state or set). The phase's at_start assignments are applied.
    void restart(double t, std::string_view phase);
    /// Variables whose values are stored with each entry of the event log.
    void set_snapshot_variables(const std::vector<std::string>& names);
    /// The names of the snapshot values, one per component.
    std::vector<std::string> snapshot_columns() const {
        return model_->column_names(snapshot_names_);
    }

    // -- Analysis (docs/analysis.md) ---------------------------------------------------------

    /// A linear model of the motion at the current point: the matrices A, B, C and D for small
    /// changes of the state, the inputs and the outputs, from central differences with two
    /// perturbation sizes, and the eigenvalues of A. The run itself is not changed. Throws
    /// flukt::Error if the model cannot be evaluated near the point.
    [[nodiscard]] LinearModel linearize(const LinearizeOptions& options);

    /// Starts carrying the sensitivities along the run from now: the state transition matrix
    /// (the identity now) and the sensitivities to the stored variables named (zero now). They
    /// follow the integration, the phase changes and the events. Replaces any earlier start.
    void start_sensitivities(const std::vector<std::string>& parameters = {});
    /// The sensitivities from their start to now. Throws flukt::Error if they were not started.
    [[nodiscard]] Sensitivities sensitivities() const;
    /// Stops carrying them.
    void stop_sensitivities() noexcept { sens_ = {}; }
    bool has_sensitivities() const noexcept { return sens_.active; }

    /// Everything the run holds, as JSON, so that restore() continues it exactly as this run
    /// would continue, bit for bit (analysis.md). Without `recordings`, the rows recorded so far
    /// are left out (the restored run records on from there). Lua's own globals are not saved:
    /// as in a copy, the scripts start afresh.
    [[nodiscard]] json save(bool recordings = true) const;
    /// A simulation that continues a saved run. The model must be built from the same
    /// configuration and data files, by the same version of Flukt; throws flukt::Error if not.
    [[nodiscard]] static Simulation restore(std::shared_ptr<const Model> model, const json& snapshot);

    [[nodiscard]] std::vector<std::string> recorder_names() const;
    /// The rows recorded so far. Throws flukt::Error for an unknown recorder.
    [[nodiscard]] const Recording& results(std::string_view recorder) const;
    /// The recording in a file format (tables.hpp): text for JSON and CSV, bytes for Parquet
    /// and MAT, with the software version, the provenance and the units.
    [[nodiscard]] std::string recording(std::string_view recorder,
                                        FileFormat format = FileFormat::json) const;
    /// Writes the recording into a file, in the format that the file's extension names (.json,
    /// .csv, .parquet or .mat), creating its folder if needed.
    void write_recording(std::string_view recorder, const std::string& path) const;
    /// The recording as CSV text, with comment lines giving the software version.
    [[nodiscard]] std::string csv(std::string_view recorder) const;
    const std::vector<LogEntry>& events() const noexcept { return log_; }
    /// The bodies released so far (phases' "releases"), one record each: {"name", "phase",
    /// "time", "epoch" (if the run has one), "vehicle", "profile", "parameters",
    /// "initial_state"}. The initial state can go straight into a configuration that flies the
    /// released body from that moment, with the same central body.
    const json& releases() const noexcept { return releases_; }

    /// The resolved configuration, or the resolved settings of one phase.
    [[nodiscard]] json resolved_config(std::string_view phase = {}) const;
    /// What the results are traced to: the software, the SHA-256 of the configuration, and the
    /// data files read with their sizes and SHA-256.
    const json& provenance() const noexcept;

    [[nodiscard]] RunStatistics statistics() const noexcept;
    const Model& model() const noexcept { return *model_; }
    const std::shared_ptr<const Model>& shared_model() const noexcept { return model_; }

private:
    struct RestoreTag {};
    /// A simulation without a start, for restore() to fill.
    Simulation(std::shared_ptr<const Model> model, RestoreTag);

    void derivatives(double t, std::span<const double> y, std::span<double> dydt) override;

    void ensure_initialized();
    bool take_step(double target);
    void after_step();
    void enter_phase(int phase, double t);
    void check_conditions_now();
    void end_phase(int kind, int index);
    void fire_event(int index);
    void record_releases(const PhaseProgram& next, double t);
    void apply(const std::vector<Assignment>& assignments);
    void constrain_velocity(double t);
    void take_over_attitude();
    void reset_here();
    void finish(const std::string& message);
    void fail(const std::string& message);

    // Lua actions. lua_action returns false if the action ended the run.
    bool lua_action(int function);
    void lua_after_step();
    std::string name_of(const VarRef& r) const;
    const VariableTable& action_variables() const override { return model_->vars; }
    std::span<const double> action_read(const VarRef& ref) override;
    void action_write(const VarRef& ref, std::span<const double> values) override;
    double action_time() const override { return time(); }
    const std::string& action_phase() const override { return phase(); }
    void action_log(const std::string& text) override { log(text); }
    void action_stop(const std::string& reason) override;

    void load_state(double t, std::span<const double> y);
    void evaluate_full(double t, std::span<const double> y);
    void evaluate_here();
    void evaluate_extras();
    /// After a public call: an error in a Lua or callback value that nothing needed still fails
    /// the run.
    void check_errors();
    /// Controllers: those that become active start at once; run those that are due.
    void activate_controllers(double t);
    void run_controllers();
    void check_available(const VarRef& r, std::string_view name) const;
    bool range_ok();
    std::vector<double> state_vector() const;
    double threshold_time(const EndCondition& e) const;
    double locate(const EndCondition& e, double t0, double g0, double t1, double g1);
    /// The state at time t within the last step, from the integrator's dense output.
    void interpolate_step(double t, std::span<double> y);
    /// The time of the first kink in the step just taken from t0, where a kink indicator
    /// changed sign from its value g0 at t0; infinity if there is none.
    double first_kink(double t0, const std::vector<double>& g0);
    /// Returns to the start of the step just taken, at t0.
    void take_step_back(double t0);
    /// Computes the initial state from the stored variables and evaluates the start of the
    /// first phase.
    void evaluate_start();
    /// Adjusts the trim variables until the trim's values are zero at the start. Returns an
    /// empty string, or why it failed.
    std::string trim();
    // Analysis (sensitivities.cpp).
    /// Evaluates the current phase at (t, y) away from the run's own point: everything, or with
    /// `full` false only what the state's rates need. A problem throws flukt::Error instead of
    /// ending the run. Leaves values_ as evaluated.
    void analysis_evaluate(double t, const std::vector<double>& y, bool full = true);
    /// The rates of all state components after an evaluation, as derivatives() gives them.
    std::vector<double> analysis_rates() const;
    /// The Jacobians of the minimal state's rate by the state (a) and by the parameters (bp) at
    /// (t, y), with the rotations measured from the attitude at y turning with the body.
    void sensitivity_jacobians(double t, std::vector<double> y, Matrix& a, Matrix& bp);
    /// Carries the sensitivities across the accepted step [t0, t1] (the dense output is valid).
    void sensitivities_step(double t0, double t1);
    /// The state just after a switch, for a state y just before it, without changing the run:
    /// an event's assignments, or the entry into the next phase.
    std::vector<double> jump_map(int kind, int index, double t, const std::vector<double>& y);
    detail::PendingSwitch sensitivities_before_switch(int kind, int index, double t,
                                                      const std::vector<double>& y);
    void sensitivities_after_switch(const detail::PendingSwitch& pending);

    /// How the body-fixed frame moves at time t (uses frame_memory_).
    IntegrationFrameMotion frame_motion(double t);

    void start_recorders();
    void record_samples(double t0, double t_end);
    void record_row(std::size_t r);
    void record_all(bool every_step_only);
    void log(const std::string& text);

    const PhaseProgram& program() const { return model_->phases[static_cast<std::size_t>(phase_)]; }

    /// A step kept for values_at().
    struct KeptStep {
        DenseStep dense;
        double end = 0.0;           ///< Where the step was cut by an event, or its end.
        std::vector<double> values; ///< The values at its start: its stored values.
        int phase = 0;
        double phase_start = 0.0;
    };

    std::shared_ptr<const Model> model_;
    const ExternalInputs* external_ = nullptr;
    bool keep_steps_ = false;
    std::vector<KeptStep> kept_;
    std::vector<double> step_values_; ///< The values at the start of the step being taken.
    std::vector<double> probe_y_;     ///< A state for values_at().
    std::vector<std::pair<int, double>> start_values_;
    std::vector<VarRef> snapshot_;
    std::vector<std::string> snapshot_names_;
    std::vector<double> values_;
    std::vector<int> cache_;
    std::vector<double> memory_;       ///< The blocks' numeric memory.
    std::vector<double> frame_memory_; ///< Earth orientation memory for frame_motion().
    std::vector<double> scratch_;
    Diagnostics diagnostics_;
    RungeKutta integrator_;
    bool integrator_ready_ = false;
    std::vector<double> integrator_atol_, integrator_rtol_;      ///< Per-state tolerances in use.
    double kink_stop_ = std::numeric_limits<double>::infinity(); ///< The next kink to stop at.
    std::vector<double> kink_g_;  ///< Kink indicators at the start of a step.
    std::vector<double> kink_y0_; ///< The state at the start of a step, for taking it back.
    int kink_step_backs_ = 0;     ///< Steps taken back in a row for kinks.
    bool values_moved_ = false;
    bool entered_once_ = false; ///< Values were evaluated away from the current point.
    bool initialized_ = false;
    RunStatus status_;
    int phase_ = 0;
    double phase_start_ = 0.0;
    long long epoch_ = 0;
    double last_entry_time_ = -1.0;
    int entries_at_same_time_ = 0;
    std::vector<double> ends_g_, stops_g_, events_g_;
    std::vector<double> g1_ends_, g1_stops_, g1_events_;
    std::vector<Recording> recordings_;
    std::vector<double> sample_origin_;
    std::vector<long long> sample_count_;
    std::vector<double> last_row_time_;
    std::vector<long long> last_row_epoch_;
    std::vector<LogEntry> log_;
    json releases_ = json::array();
    LuaState lua_;
    std::string eval_error_;              ///< The first error of a callback definition.
    std::vector<double> controller_next_; ///< Per controller: when it runs next.
    std::vector<char> controller_active_; ///< Per controller: active in the current phase.
    long long phase_entries_ = 0;
    bool action_changed_ = false;      ///< The current action or controller assigned a value.
    bool action_extras_fresh_ = false; ///< Every variable was evaluated during this action.
    bool action_stop_ = false;
    std::string action_stop_reason_;
    long long steps_ = 0;
    long long rejected_before_ = 0;
    long long evaluations_before_ = 0;
    SensitivityState sens_;
};

} // namespace flukt
