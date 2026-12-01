#pragma once

// Groups of simulations: several vehicles flown together (docs/groups.md).

#include <flukt/core/block.hpp>
#include <flukt/core/expression.hpp>
#include <flukt/core/units.hpp>
#include <flukt/core/variables.hpp>
#include <flukt/io/json.hpp>
#include <flukt/io/tables.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/vec3.hpp>
#include <flukt/sim/action.hpp>
#include <flukt/sim/batch.hpp>
#include <flukt/sim/callbacks.hpp>
#include <flukt/sim/model.hpp>
#include <flukt/sim/simulation.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace flukt {

namespace detail {

/// What a group holds; copied as it is when a group is copied (see Group).
struct GroupState {
    struct Member {
        Member(std::string member_name, Simulation simulation)
            : name(std::move(member_name)), sim(std::move(simulation)) {}

        std::string name;
        Simulation sim;
        int base = 0;         ///< Offset of the member's values in the group's values.
        bool ended = false;   ///< Its run has finished or failed.
        bool joined = true;   ///< It has joined the group (members that join later have not yet).
        double offset = 0.0;  ///< The group's time at the member's time zero.
        /// How a member joins later: from another member's release, or when a condition holds.
        struct Join {
            bool release = false;
            std::size_t source = 0;  ///< The member that releases it.
            std::string name;        ///< The release's name.
            std::size_t seen = 0;    ///< The source's release records looked at so far.
            std::optional<Condition> when;
            double g = 0.0;          ///< The condition's value at the start of an interval.
            /// Start values of its stored variables, from group variables when it joins.
            std::vector<std::pair<std::string, Expression>> values;
        };
        std::optional<Join> join;
        json config;            ///< Its configuration, for building it when it joins.
        json joined_config;     ///< The configuration it joined with (for restoring it).
        /// Start values of its stored variables (a Monte Carlo run's).
        std::vector<std::pair<std::string, double>> start;
        std::string dir;        ///< The folder its configuration's file names refer to.
        std::vector<std::string> external_inputs;
        bool inertial = true; ///< Integrates in an inertial frame (or the flat frame).
        int stage = 0;        ///< Stepped after the members it reads continuously.
        bool keep_steps = false;
        std::shared_ptr<ExternalInputs> inputs; ///< Null without continuous links.
        // The variables the geometry reads, as offsets into the member's values.
        int r_inertial = -1, v_inertial = -1, c_inertial_fixed = -1, r_fixed = -1;
        int v_fixed = -1, omega = -1, omega_rate = -1, c_int_fixed = -1, acceleration = -1;
        int c_int_body = -1, body_rate = -1, latitude = -1, longitude = -1;
    };
    struct Link {
        std::size_t member = 0; ///< The receiving member.
        std::string variable;   ///< The receiving stored variable, the member's name for it.
        std::string name;       ///< The receiving variable's group name.
        VarRef from;            ///< The source, a group variable.
        bool continuous = false;
        std::vector<std::size_t> sources; ///< The members whose values the source needs.
        int sensor = -1;          ///< The sensor whose outputs it passes on, delivered as it measures.
        double latency = 0.0;     ///< Seconds from the value's moment to its delivery.
        double dropouts = 0.0;    ///< The fraction of values that never arrive.
        /// Links of one message share its random numbers: they arrive, or are lost, together.
        std::string message;
        std::uint64_t key = 0;    ///< Its stream of random numbers (its message's).
    };
    /// A value on its way through a link with latency.
    struct Delivery {
        std::size_t link = 0;
        double time = 0.0;
        std::vector<double> values;
    };
    /// A fixed point on the central body (sensors at a site).
    struct Site {
        std::string name;
        double latitude = 0.0, longitude = 0.0, altitude = 0.0;
        Vec3 position;                   ///< Body-fixed frame.
        Mat3 c_fixed_ned = Mat3::identity(); ///< Its north-east-down axes in the fixed frame.
        int base = 0;
    };
    /// A sensor that observes a member from a site or from another member (sensing.md).
    struct Sensor {
        enum class Frame { local, fixed, inertial, body, lvlh };
        std::string name;
        bool on_site = true;
        std::size_t on = 0;     ///< The site or member it is on.
        std::size_t target = 0; ///< The member it observes.
        Frame frame = Frame::local;
        double period = 1.0;
        double next = 0.0;      ///< When it measures next.
        long long count = 0;    ///< Measurements made (the index of its random numbers).
        Vec3 offset;            ///< Where it is on a member, body frame.
        Vec3 boresight{1.0, 0.0, 0.0};
        double field_of_view = -1.0; ///< Half-angle about the boresight (rad); none if below 0.
        double min_range = 0.0, max_range = 0.0; ///< max_range 0: none.
        bool has_mask = false;
        double elevation_mask = 0.0;
        /// Standard deviations of the noise of range, azimuth, elevation and range rate:
        /// definitions in group variables (such as the sensor's true range).
        std::array<std::optional<Expression>, 4> sd;
        std::array<double, 4> bias{};
        double range_resolution = 0.0, angle_resolution = 0.0;
        std::optional<Expression> detection; ///< Probability of detecting a visible target.
        std::uint64_t key = 0;
        int base = 0;
        std::vector<double> held; ///< Its outputs as last measured.
    };
    enum class PairFrame { inertial, fixed, lvlh, body };
    struct Pair {
        std::string name;
        std::size_t from = 0, to = 0;
        PairFrame frame = PairFrame::inertial;
        int base = 0; ///< Offset of its outputs in the group's values.
    };
    struct GroupRecorder {
        std::string name;
        std::string file;
        double every = 0.0;  ///< Seconds between rows; 0 records at every exchange.
        long long count = 0; ///< Rows of the grid recorded so far.
        std::vector<int> slots;
        std::vector<Conversion> conversions;
        Recording recording;
        double last_time = -1.0;
    };
    struct GroupEvent {
        std::string name;
        Condition when;
        bool stops = false;
        std::string message;
        struct Set {
            std::size_t member = 0;
            std::string variable;
            std::vector<double> values;
        };
        std::vector<Set> set;
        double g = 0.0; ///< The condition's value at the start of the coming interval.
    };
    struct GroupController {
        std::string name;
        Callbacks::Controller function;
        double period = 0.0;
        double next = 0.0;
    };

    std::vector<Member> members_;
    std::vector<Link> links_;
    std::vector<Pair> pairs_;
    std::vector<GroupRecorder> recorders_;
    std::vector<GroupEvent> events_;
    std::vector<GroupController> controllers_;
    std::vector<Site> sites_;
    std::vector<Sensor> sensors_;
    std::vector<Delivery> pending_; ///< Values on their way through links with latency.
    double seed_ = 1.0;             ///< The group's seed for its own random numbers.
    SetupOptions options_; ///< For members that join later.
    std::optional<Epoch> epoch_; ///< The group's epoch, if its members have one.
    std::vector<VarRef> snapshot_;  ///< Group variables stored with each log entry.
    std::vector<std::string> snapshot_names_;
    /// Per member: its continuous links, by input index.
    std::vector<std::vector<std::size_t>> input_links_;
    VariableTable vars_;
    std::vector<double> values_;
    std::vector<double> probe_; ///< Group values at a moment inside an interval.
    std::optional<Condition> stop_;
    double stop_g_ = 0.0;
    double stop_time_ = 0.0;
    bool has_stop_time_ = false;
    double exchange_ = 0.0;   ///< Seconds between exchanges.
    long long exchanges_ = 0; ///< Exchanges made since the start, the one at time zero first.
    int stages_ = 1;
    int threads_ = 1;
    bool checkpoints_ = false; ///< Events act, or a stop condition is located, in intervals.
    bool stop_asked_ = false;
    std::string stop_reason_;
    std::string phase_name_ = "group";
    double time_ = 0.0;
    RunStatus status_;
    std::vector<LogEntry> log_;
    json config_;
    json provenance_;
};

} // namespace detail

/// Several single-body simulations, its members, flown together: stepped to common times (the
/// exchange times), told about each other through links (held from one exchange to the next, or
/// continuous), compared by their relative geometry, watched for events between them, and
/// recorded on one time grid. The members only exchange information; nothing in a group pushes
/// on a member.
///
/// A group's variables are `time` (seconds since the group's start), each member's variables
/// with the member's name in front (`chaser.geo.altitude`), and the outputs of each pair of the
/// relative geometry (`approach.range`).
///
/// Copying a group copies its members' runs, as copying a Simulation does.
class Group : private detail::GroupState, private ActionHost {
public:
    Group(const Group& other);
    Group(Group&& other);
    Group& operator=(const Group& other);
    Group& operator=(Group&& other);
    ~Group() override = default;

    /// Reads a group file (JSON with comments allowed) and sets the group up, with its members.
    /// Throws ConfigError for problems in the group file or in a member's configuration. The
    /// callbacks of `options` serve the members and the group's controllers.
    [[nodiscard]] static Group from_file(const std::string& path, const SetupOptions& options = {});
    /// Sets a group up from the text of a group file. Relative file names refer to `base_dir`.
    [[nodiscard]] static Group from_text(std::string_view text, const std::string& base_dir = {},
                                         const SetupOptions& options = {});
    /// Sets a group up from a group file's tree. Members may give their configurations as
    /// trees too ("configuration": {...}) instead of file names.
    [[nodiscard]] static Group from_config(const json& config, const std::string& base_dir = {},
                                           const SetupOptions& options = {});

    /// Runs until the group's stop condition or an event that stops it, or until every member's
    /// run has ended. Throws flukt::Error if nothing can end it.
    const RunStatus& run();
    /// Runs until group time `t`, landing every member on it, unless the group ends earlier.
    const RunStatus& advance_to(double t);
    [[nodiscard]] double time() const noexcept { return time_; }
    const RunStatus& status() const noexcept { return status_; }

    /// The members' names, in the order of their names.
    [[nodiscard]] std::vector<std::string> member_names() const;
    /// A member's simulation. Throws flukt::Error for an unknown name. Stepping a member by
    /// itself takes it away from the group's time; use the group's functions to run.
    [[nodiscard]] Simulation& member(std::string_view name);
    [[nodiscard]] const Simulation& member(std::string_view name) const;

    /// The value of a scalar group variable or component. Throws flukt::Error for unknown
    /// names and for vectors (use get_values).
    [[nodiscard]] double get(std::string_view name) const;
    /// All values of a group variable.
    [[nodiscard]] std::vector<double> get_values(std::string_view name) const;
    /// Assigns a stored variable of a member, by its group name ("chaser.mode"), between steps.
    void set(std::string_view name, double value);
    void set_values(std::string_view name, std::span<const double> values);
    /// The names of all group variables.
    [[nodiscard]] std::vector<std::string> variable_names() const { return vars_.names(); }
    /// The table of group variables (names, shapes, units, descriptions).
    [[nodiscard]] const VariableTable& variables() const noexcept { return vars_; }

    /// The group's recorders, in the order of their names.
    [[nodiscard]] std::vector<std::string> recorder_names() const;
    /// The rows recorded so far. Throws flukt::Error for an unknown recorder.
    [[nodiscard]] const Recording& results(std::string_view recorder) const;
    /// A recording as a table, with the group's provenance.
    [[nodiscard]] ResultTable recording_table(std::string_view recorder) const;
    /// The recording in a file format (tables.hpp).
    [[nodiscard]] std::string recording(std::string_view recorder,
                                        FileFormat format = FileFormat::json) const;
    /// Writes the recording into a file, in the format its extension names.
    void write_recording(std::string_view recorder, const std::string& path) const;
    /// The file a recorder names ("file"), or an empty string.
    [[nodiscard]] std::string recorder_file(std::string_view recorder) const;

    /// The group's event log: its start, its events, members whose runs end, and its own end.
    /// Each member keeps its own log as well (member(name).events()).
    const std::vector<LogEntry>& events() const noexcept { return log_; }
    /// What the group's results are traced to: the group file's SHA-256 and each member's
    /// provenance.
    const json& provenance() const noexcept { return provenance_; }
    /// The group file as Flukt understood it, with its provenance.
    [[nodiscard]] json resolved_config() const;
    /// Group variables whose values are stored with each later entry of the group's log.
    void set_snapshot_variables(const std::vector<std::string>& names);
    /// The names of the snapshot values, one per component.
    [[nodiscard]] std::vector<std::string> snapshot_columns() const;

    /// Everything the group holds, as JSON, so that restore() continues it exactly as it would
    /// have continued, bit for bit: its own state and each member's saved run. Without
    /// `recordings`, the rows recorded so far are left out.
    [[nodiscard]] json save(bool recordings = true) const;
    /// A group that continues a saved one. It is set up from the same group file (and the same
    /// members' configurations and data); throws flukt::Error if it is not.
    [[nodiscard]] static Group restore(const json& config, const std::string& base_dir,
                                       const json& snapshot, const SetupOptions& options = {});

    /// The same group afresh at time zero, its members' stored variables starting from other
    /// values: {"member.variable", value}; "random.seed" gives each member a seed of its own.
    /// The members' models are shared, so this is quick.
    [[nodiscard]] Group restart(const std::vector<std::pair<std::string, double>>& start) const;
    /// The group file's "monte_carlo" section, or null.
    [[nodiscard]] json study_section() const { return config_.value("monte_carlo", json()); }
    /// Checks a study before any run: the dispersed variables must be members' stored variables
    /// that can start from other values, the outputs group variables. Throws ConfigError.
    void check_study(const MonteCarloSpec& spec) const;
    /// Runs a Monte Carlo study of the group, each run a fresh copy of it (restart) with the
    /// values drawn for it, on the study's threads. The results do not depend on the number of
    /// threads. Outputs are group variables at each run's end; event outputs, at each entry of
    /// the group's log.
    [[nodiscard]] std::vector<BatchResult> study(const MonteCarloSpec& spec) const;
    /// The names of output columns: one per component of each group variable.
    [[nodiscard]] std::vector<std::string> column_names(const std::vector<std::string>& names) const;
    [[nodiscard]] std::vector<std::string> column_units(const std::vector<std::string>& names) const;

private:
    Group() = default;

    /// What a member reads continuously from others: its external inputs.
    class MemberInputs;

    void build(const json& config, const std::string& base_dir, const SetupOptions& options);
    void parse_events(const json& config, const std::vector<std::string>& order,
                      const std::vector<std::shared_ptr<const Model>>& models);
    void parse_controllers(const json& config, const SetupOptions& options);
    void check_world(const std::vector<std::string>& order,
                     const std::vector<std::shared_ptr<const Model>>& models,
                     const std::vector<bool>& joins_later) const;
    /// Adds a member's variables to the group's; returns where its values begin.
    int add_member_variables(const std::string& name, const Model& model);
    void add_pair_variables(Pair& p, const std::vector<std::string>& order);
    void rebind();
    void start();
    void refresh();
    /// The group's values at time t of the interval just stepped, into `out`: from the members'
    /// kept steps, the pairs computed. Only the members in `which` (all if empty).
    void values_at(double t, std::span<double> out, const std::vector<std::size_t>& which = {});
    void compute_pair(const Pair& p, std::span<double> values) const;
    void continuous_input(std::size_t member, int index, double t, std::span<double> out);
    void step_members(double t);
    void interval(double t);
    /// What happens at a moment: recording at exchanges, controllers, sensors, links,
    /// deliveries; then the events and joins whose conditions these made true. At the start
    /// the conditions are taken as the first moment leaves them.
    void act_at(bool exchange, bool starting = false);
    /// The events' and joins' conditions, and the stop condition's, as the next interval starts.
    void take_conditions();
    void apply_links(std::optional<std::size_t> only = std::nullopt);
    void parse_sensors(const json& config, const std::vector<std::string>& order,
                       const std::vector<std::shared_ptr<const Model>>& models);
    /// A link's source in the group's values (or values like them).
    static std::span<const double> source_of(const Link& l, std::span<const double> values);
    /// The streams of random numbers of the sensors and links, from the group's seed.
    void make_keys();
    /// Sends a link's value now: dropped, delivered at once, or on its way. The moment's index
    /// (the sensor's measurement or the exchange) picks its random number.
    void send(std::size_t link, std::span<const double> values, std::uint64_t moment);
    void deliver_due();
    void measure(Sensor& s);
    /// The sensors' outputs as held, with their ages at time t.
    void fill_sensors(std::span<double> values, double t) const;
    /// The next time something happens between exchanges: a sensor, a delivery.
    double next_event_time() const;
    /// Members that join in the interval just stepped, up to t_end.
    void join_members(double t0, double t_end);
    void join(std::size_t member, double t, const json* release);
    void record_grid(double t0, double t1);
    void record_row(GroupRecorder& r, std::span<const double> values, double t);
    void check_members();
    void finish(const std::string& message);
    void fail(const std::string& message);
    void log(const std::string& text);
    /// An entry with the snapshot variables from `values` (the group's at that moment).
    void log(const std::string& text, std::span<const double> values);
    void reset_run();
    const Member& member_named(std::string_view name) const;
    VarRef resolve(std::string_view name) const;
    /// The member whose values a group variable is part of, or none for time and pairs.
    std::optional<std::size_t> member_of(const VarRef& ref) const;

    // ActionHost, for group controllers.
    const VariableTable& action_variables() const override { return vars_; }
    std::span<const double> action_read(const VarRef& ref) override;
    void action_write(const VarRef& ref, std::span<const double> values) override;
    double action_time() const override { return time_; }
    const std::string& action_phase() const override { return phase_name_; }
    void action_log(const std::string& text) override { log(text); }
    void action_stop(const std::string& reason) override {
        stop_reason_ = reason;
        stop_asked_ = true;
    }
};

} // namespace flukt
