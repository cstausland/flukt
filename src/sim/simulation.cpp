#include "initial_state.hpp"

#include <flukt/core/units_json.hpp>
#include <flukt/core/error.hpp>
#include <flukt/io/files.hpp>
#include <flukt/io/output.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/math/roots.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/sim/action.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/version.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <sstream>

namespace flukt {

namespace {

constexpr double infinity = std::numeric_limits<double>::infinity();

std::string format_time(double t) {
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%.9g", t);
    return buffer;
}

std::string format_number(double x) {
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%.10g", x);
    return buffer;
}

} // namespace

const std::vector<double>& Recording::column(std::string_view column_name) const {
    for (std::size_t i = 0; i < columns.size(); ++i) {
        if (columns[i] == column_name) {
            return data[i];
        }
    }
    throw Error("recorder '" + name + "' has no column '" + std::string(column_name) + "'." +
                did_you_mean(column_name, columns));
}

// ---------------------------------------------------------------------------------------------
// Construction

Simulation::Simulation(std::shared_ptr<const Model> model) : model_(std::move(model)) {
    if (!model_) {
        throw Error("a simulation needs a model");
    }
    initialize();
}

Simulation::Simulation(std::shared_ptr<const Model> model, const ExternalInputs* inputs)
    : model_(std::move(model)), external_(inputs) {
    if (!model_) {
        throw Error("a simulation needs a model");
    }
    initialize();
}

Simulation::Simulation(std::shared_ptr<const Model> model,
                       const std::vector<std::pair<std::string, double>>& start_values,
                       const ExternalInputs* inputs)
    : model_(std::move(model)), external_(inputs) {
    if (!model_) {
        throw Error("a simulation needs a model");
    }
    for (const auto& [name, value] : start_values) {
        start_values_.emplace_back(model_->start_slot(name), value);
    }
    initialize();
}

Simulation Simulation::from_config(const json& config, const std::string& base_dir,
                                   const SetupOptions& options) {
    return Simulation(build_model(config, base_dir, options));
}

Simulation Simulation::from_text(std::string_view text, const std::string& base_dir,
                                 const SetupOptions& options) {
    return from_config(parse_json(text, "the configuration"), base_dir, options);
}

Simulation Simulation::from_file(const std::string& path, const SetupOptions& options) {
    std::string text;
    try {
        text = options.files ? options.files->read(path, "") : DiskFileProvider().read(path, "");
    } catch (const Error& e) {
        throw ConfigError("", e.what());
    }
    return from_config(parse_json(text, path), parent_folder(path), options);
}

// ---------------------------------------------------------------------------------------------
// Evaluation

void Simulation::load_state(double t, std::span<const double> y) {
    double* v = values_.data();
    v[model_->time_slot] = t;
    v[model_->phase_time_slot] = t - phase_start_;
    int k = 0;
    for (const StateEntry& s : model_->states) {
        for (int i = 0; i < s.size; ++i) {
            v[s.offset + i] = y[k++];
        }
    }
}

void Simulation::derivatives(double t, std::span<const double> y, std::span<double> dydt) {
    load_state(t, y);
    // Only the last evaluation's problems matter: the one at the accepted point.
    diagnostics_.clear();
    EvalContext ctx{values_, cache_, &diagnostics_,
                    lua_.get(),     &eval_error_,  memory_, external_};
    const PhaseProgram& p = program();
    for (const Block* b : p.derivative) {
        b->evaluate(ctx);
    }
    const double* v = values_.data();
    int k = 0;
    for (std::size_t i = 0; i < model_->states.size(); ++i) {
        const int rate = p.rate_offsets[i];
        const int n = model_->states[i].size;
        for (int j = 0; j < n; ++j) {
            dydt[k++] = rate >= 0 ? v[rate + j] : 0.0;
        }
    }
}

void Simulation::evaluate_full(double t, std::span<const double> y) {
    load_state(t, y);
    diagnostics_.clear();
    EvalContext ctx{values_, cache_, &diagnostics_,
                    lua_.get(),     &eval_error_,  memory_, external_};
    const PhaseProgram& p = program();
    for (const Block* b : p.derivative) {
        b->evaluate(ctx);
    }
    for (const Block* b : p.output) {
        b->evaluate(ctx);
    }
}

void Simulation::evaluate_here() {
    const std::vector<double> y = state_vector();
    evaluate_full(time(), y);
}

void Simulation::evaluate_extras() {
    // Range problems in blocks that nothing depends on are not errors.
    EvalContext ctx{values_, cache_, nullptr,
                    lua_.get(),     &eval_error_,  memory_, external_};
    for (const Block* b : program().extra) {
        b->evaluate(ctx);
    }
}

void Simulation::set_external_inputs(const ExternalInputs* inputs) {
    external_ = inputs;
    if (initialized_) {
        evaluate_here();
        evaluate_extras();
    }
}

void Simulation::keep_steps(bool keep) {
    keep_steps_ = keep;
    if (!keep) {
        kept_.clear();
    }
}

double Simulation::kept_from() const noexcept {
    return kept_.empty() ? time() : kept_.front().dense.t0;
}

void Simulation::values_at(double t, std::span<double> out) {
    if (out.size() != values_.size()) {
        throw Error("values_at: expected room for " + std::to_string(values_.size()) + " values");
    }
    if (t >= time()) {
        std::copy(values_.begin(), values_.end(), out.begin());
        return;
    }
    // The last kept step that starts at or before t: after a jump, the step that follows it.
    auto it = kept_.rbegin();
    while (it != kept_.rend() && it->dense.t0 > t) {
        ++it;
    }
    if (it == kept_.rend() || t > it->end) {
        throw Error("values_at: " + format_time(t) +
                    " s is not within the kept steps of the run (" + format_time(kept_from()) +
                    " s to " + format_time(time()) + " s)");
    }
    const KeptStep& k = *it;
    probe_y_.resize(static_cast<std::size_t>(model_->state_size));
    k.dense.interpolate(t, probe_y_);
    std::copy(k.values.begin(), k.values.end(), out.begin());
    double* v = out.data();
    v[model_->time_slot] = t;
    v[model_->phase_time_slot] = t - k.phase_start;
    int index = 0;
    for (const StateEntry& s : model_->states) {
        for (int i = 0; i < s.size; ++i) {
            v[s.offset + i] = probe_y_[static_cast<std::size_t>(index++)];
        }
    }
    // Problems found here are not the run's.
    std::string error;
    EvalContext ctx{out, cache_, nullptr, lua_.get(), &error, memory_, external_};
    const PhaseProgram& p = model_->phases[static_cast<std::size_t>(k.phase)];
    for (const Block* b : p.derivative) {
        b->evaluate(ctx);
    }
    for (const Block* b : p.output) {
        b->evaluate(ctx);
    }
    for (const Block* b : p.extra) {
        b->evaluate(ctx);
    }
}

Simulation::Checkpoint Simulation::checkpoint() {
    ensure_initialized();
    Checkpoint c;
    for (const Recording& r : recordings_) {
        c.rows.push_back(r.rows());
    }
    c.log_entries = log_.size();
    // Copied without what return_to() keeps or cuts back.
    std::vector<Recording> recordings;
    std::vector<LogEntry> log;
    std::vector<KeptStep> kept;
    LuaState lua;
    recordings.swap(recordings_);
    log.swap(log_);
    kept.swap(kept_);
    std::swap(lua, lua_);
    try {
        c.copy = std::make_shared<const Simulation>(*this);
    } catch (...) {
        recordings.swap(recordings_);
        log.swap(log_);
        kept.swap(kept_);
        std::swap(lua, lua_);
        throw;
    }
    recordings.swap(recordings_);
    log.swap(log_);
    kept.swap(kept_);
    std::swap(lua, lua_);
    return c;
}

void Simulation::return_to(const Checkpoint& c) {
    std::vector<Recording> recordings = std::move(recordings_);
    std::vector<LogEntry> log = std::move(log_);
    LuaState lua = std::move(lua_);
    const ExternalInputs* external = external_;
    const bool keep = keep_steps_;
    *this = *c.copy;
    lua_ = std::move(lua);
    external_ = external;
    keep_steps_ = keep;
    kept_.clear();
    for (std::size_t r = 0; r < recordings.size() && r < c.rows.size(); ++r) {
        for (std::vector<double>& column : recordings[r].data) {
            column.resize(c.rows[r]);
        }
    }
    recordings_ = std::move(recordings);
    log.resize(c.log_entries);
    log_ = std::move(log);
}

void Simulation::check_available(const VarRef& r, std::string_view name) const {
    const PhaseProgram& p = program();
    for (int k = 0; k < r.size; ++k) {
        if (p.available[static_cast<std::size_t>(r.offset + k)] == 0) {
            const std::string& reason =
                model_->unavailable_reason[static_cast<std::size_t>(r.variable)];
            throw Error("'" + std::string(name) + "' has no value in phase '" + p.name + "'" +
                        (reason.empty() ? std::string(": nothing defines or computes it there")
                                        : ": " + reason));
        }
    }
}

bool Simulation::range_ok() {
    if (lua_ && lua_->failed()) {
        fail(lua_->error());
        return false;
    }
    if (!eval_error_.empty()) {
        fail(eval_error_);
        return false;
    }
    if (diagnostics_.outside == nullptr) {
        return true;
    }
    std::string why = diagnostics_.outside->explain_outside(values_, model_->vars);
    if (why.empty()) {
        why = "a table was looked up outside its range in " + diagnostics_.outside->label();
    }
    fail(why);
    return false;
}

std::vector<double> Simulation::state_vector() const {
    std::vector<double> y;
    y.reserve(static_cast<std::size_t>(model_->state_size));
    for (const StateEntry& s : model_->states) {
        for (int i = 0; i < s.size; ++i) {
            y.push_back(values_[static_cast<std::size_t>(s.offset + i)]);
        }
    }
    return y;
}

// ---------------------------------------------------------------------------------------------
// Running

void Simulation::ensure_initialized() {
    if (!initialized_) {
        initialize();
    }
}

void Simulation::initialize() {
    const Model& m = *model_;
    sens_ = {};
    // A fresh Lua state: the scripts run again, so Lua globals start afresh.
    lua_.reset(m.lua ? std::make_unique<LuaRuntime>(m.lua, m.vars) : nullptr);
    eval_error_.clear();
    controller_next_.assign(m.controller_names.size(), infinity);
    controller_active_.assign(m.controller_names.size(), 0);
    values_.assign(static_cast<std::size_t>(m.vars.value_count()), 0.0);
    cache_.assign(static_cast<std::size_t>(m.cache_size), 0);
    memory_.assign(static_cast<std::size_t>(m.memory_size), 0.0);
    frame_memory_.assign(
        static_cast<std::size_t>(m.frames.orientation ? m.frames.orientation->memory_size() : 0),
        0.0);
    scratch_.assign(static_cast<std::size_t>(m.state_size), 0.0);
    for (const auto& [slot, value] : m.initial_values) {
        values_[static_cast<std::size_t>(slot)] = value;
    }
    for (const auto& [slot, value] : start_values_) {
        values_[static_cast<std::size_t>(slot)] = value;
    }
    for (const Model::ParameterRange& r : m.parameter_ranges) {
        const double v = values_[static_cast<std::size_t>(r.slot)];
        if (!(v >= r.min && v <= r.max)) {
            auto number = [](double x) {
                std::ostringstream s;
                s.precision(12);
                s << x;
                return s.str();
            };
            const std::string unit = r.unit.empty() ? "" : " " + r.unit;
            initialized_ = false;
            throw Error("the vehicle's parameter '" + r.name + "' is " + number(v) + unit +
                        ", outside its range [" + number(r.min) + ", " + number(r.max) + "]" +
                        unit);
        }
    }
    status_ = RunStatus{};
    log_.clear();
    releases_ = json::array();
    steps_ = 0;
    rejected_before_ = 0;
    evaluations_before_ = 0;
    epoch_ = 0;
    last_entry_time_ = -1.0;
    entries_at_same_time_ = 0;
    integrator_ready_ = false;
    kink_stop_ = infinity;
    kink_step_backs_ = 0;
    entered_once_ = false;
    recordings_.clear();
    for (const RecorderSpec& r : m.recorders) {
        Recording rec;
        rec.name = r.name;
        rec.columns = r.columns;
        rec.units = r.units;
        rec.data.assign(r.columns.size(), {});
        recordings_.push_back(std::move(rec));
    }
    sample_origin_.assign(m.recorders.size(), 0.0);
    sample_count_.assign(m.recorders.size(), 0);
    last_row_time_.assign(m.recorders.size(), -infinity);
    last_row_epoch_.assign(m.recorders.size(), -1);
    initialized_ = true;
    phase_ = 0;
    phase_start_ = 0.0;
    // Evaluate the first phase once, so that its at_start sees the initial values.
    evaluate_start();
    std::string trim_error;
    if (m.trim) {
        trim_error = trim();
    }
    // After the first evaluation, so that the snapshot values of the entry are the initial ones.
    log("start");
    if (!trim_error.empty()) {
        fail(trim_error);
        return;
    }
    enter_phase(0, 0.0);
    evaluate_extras();
    check_errors();
    if (m.sensitivities && status_.running()) {
        start_sensitivities(*m.sensitivities);
    }
}

void Simulation::evaluate_start() {
    const Model& m = *model_;
    if (m.initial_state_fixed) {
        for (const auto& [slot, value] : m.initial_state_values) {
            values_[static_cast<std::size_t>(slot)] = value;
        }
    } else {
        // The initial state depends on stored variables, which this run may start elsewhere.
        const detail::NumberSource number = [&](const json& v, const std::string& w,
                                                std::string_view unit) -> double {
            if (v.is_number()) {
                return v.get<double>();
            }
            if (has_unit(v)) {
                return number_in(v, unit, w);
            }
            return m.initial_expressions.at(w).evaluate(values_);
        };
        const detail::InitialState s0 =
            detail::compute_initial_state(m.initial_state, m.frames, number);
        for (const auto& [slot, value] : detail::initial_state_values(s0, m.vars)) {
            values_[static_cast<std::size_t>(slot)] = value;
        }
    }
    const PhaseProgram& p0 = m.phases.front();
    for (const auto& [slot, value] : p0.constants) {
        values_[static_cast<std::size_t>(slot)] = value;
    }
    EvalContext ctx{values_, cache_, nullptr,
                    lua_.get(),     &eval_error_,  memory_, external_};
    for (const Block* b : p0.entry) {
        b->evaluate(ctx);
    }
    const std::vector<double> y = state_vector();
    evaluate_full(0.0, y);
    evaluate_extras();
}

std::string Simulation::trim() {
    const Model::Trim& t = *model_->trim;
    const std::size_t n = t.adjust.size();
    std::vector<double> x(n), r(n), r_try(n), x_try(n);
    std::vector<double> jac(n * n);
    for (std::size_t i = 0; i < n; ++i) {
        x[i] = values_[static_cast<std::size_t>(t.adjust[i])];
    }
    // The values to make zero, for the adjusted variables at x. False if the evaluation failed.
    auto residuals = [&](const std::vector<double>& at, std::vector<double>& out) {
        for (std::size_t i = 0; i < n; ++i) {
            values_[static_cast<std::size_t>(t.adjust[i])] = at[i];
        }
        evaluate_start();
        bool finite = true;
        for (std::size_t i = 0; i < n; ++i) {
            out[i] = values_[static_cast<std::size_t>(t.zero[i])];
            finite = finite && std::isfinite(out[i]);
        }
        return finite && eval_error_.empty() && !(lua_ && lua_->failed());
    };
    auto converged = [&](const std::vector<double>& res) {
        return std::all_of(res.begin(), res.end(),
                           [&](double v) { return std::abs(v) <= t.tolerance; });
    };
    auto describe = [&](const std::vector<double>& res) {
        std::string s;
        for (std::size_t i = 0; i < n; ++i) {
            s += (i ? ", " : "") + t.zero_names[i] + " = " + format_number(res[i]);
        }
        return s;
    };
    if (!residuals(x, r)) {
        return "trim: the model cannot be evaluated at the starting values" +
               (eval_error_.empty() ? std::string() : ": " + eval_error_);
    }
    // The scale of each value, for the step-halving test: its size at the start.
    std::vector<double> scale(n);
    for (std::size_t i = 0; i < n; ++i) {
        scale[i] = std::max(std::abs(r[i]), t.tolerance);
    }
    auto size = [&](const std::vector<double>& res) {
        double s = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            s += (res[i] / scale[i]) * (res[i] / scale[i]);
        }
        return s;
    };
    for (int iteration = 0; iteration < t.max_iterations && !converged(r); ++iteration) {
        // The Jacobian by central differences.
        for (std::size_t j = 0; j < n; ++j) {
            const double h = 1e-6 * std::max(1.0, std::abs(x[j]));
            x_try = x;
            x_try[j] = x[j] + h;
            std::vector<double> up(n), down(n);
            bool ok = residuals(x_try, up);
            x_try[j] = x[j] - h;
            ok = residuals(x_try, down) && ok;
            if (!ok) {
                residuals(x, r);
                return "trim: the model cannot be evaluated near " + t.adjust_names[j] + " = " +
                       format_number(x[j]) +
                       (eval_error_.empty() ? std::string() : ": " + eval_error_);
            }
            for (std::size_t i = 0; i < n; ++i) {
                jac[i * n + j] = (up[i] - down[i]) / (2.0 * h);
            }
        }
        // Newton's step: solve J dx = -r by Gaussian elimination with partial pivoting.
        std::vector<double> a = jac, dx(n);
        for (std::size_t i = 0; i < n; ++i) {
            dx[i] = -r[i];
        }
        for (std::size_t c = 0; c < n; ++c) {
            std::size_t pivot = c;
            for (std::size_t i = c + 1; i < n; ++i) {
                if (std::abs(a[i * n + c]) > std::abs(a[pivot * n + c])) {
                    pivot = i;
                }
            }
            if (!(std::abs(a[pivot * n + c]) > 0.0)) {
                residuals(x, r);
                return "trim: the adjusted variables do not change the values independently (" +
                       t.adjust_names[c] +
                       " has no effect of its own), so they cannot all be "
                       "made zero";
            }
            if (pivot != c) {
                for (std::size_t k = 0; k < n; ++k) {
                    std::swap(a[c * n + k], a[pivot * n + k]);
                }
                std::swap(dx[c], dx[pivot]);
            }
            for (std::size_t i = c + 1; i < n; ++i) {
                const double f = a[i * n + c] / a[c * n + c];
                for (std::size_t k = c; k < n; ++k) {
                    a[i * n + k] -= f * a[c * n + k];
                }
                dx[i] -= f * dx[c];
            }
        }
        for (std::size_t c = n; c-- > 0;) {
            for (std::size_t k = c + 1; k < n; ++k) {
                dx[c] -= a[c * n + k] * dx[k];
            }
            dx[c] /= a[c * n + c];
        }
        // Take the step, halved until the values shrink.
        double lambda = 1.0;
        bool improved = false;
        for (int halving = 0; halving < 30; ++halving) {
            for (std::size_t i = 0; i < n; ++i) {
                x_try[i] = x[i] + lambda * dx[i];
            }
            if (residuals(x_try, r_try) && size(r_try) < size(r)) {
                improved = true;
                break;
            }
            lambda *= 0.5;
        }
        if (!improved) {
            residuals(x, r);
            return "trim: no step makes the values smaller; they are " + describe(r) +
                   ". Try other starting values for " + t.adjust_names.front() +
                   (n > 1 ? " and the other adjusted variables" : "");
        }
        x = x_try;
        r = r_try;
    }
    // Leave the run at the solution, evaluated there.
    const bool ok = residuals(x, r);
    if (!ok || !converged(r)) {
        return "trim: did not converge in " + std::to_string(t.max_iterations) +
               " iterations; the values are " + describe(r);
    }
    std::string text = "trim:";
    for (std::size_t i = 0; i < n; ++i) {
        text += (i ? ", " : " ") + t.adjust_names[i] + " = " + format_number(x[i]);
    }
    log(text);
    return {};
}

double Simulation::time() const noexcept {
    return initialized_ ? values_[static_cast<std::size_t>(model_->time_slot)] : 0.0;
}

const std::string& Simulation::phase() const {
    return model_->phases[static_cast<std::size_t>(phase_)].name;
}

const RunStatus& Simulation::run() {
    if (!model_->can_end) {
        throw Error(
            "this configuration never ends by itself: add \"stop\" to setup, or \"until\" to the "
            "last phase; or use advance_to");
    }
    return advance_to(infinity);
}

const RunStatus& Simulation::advance_to(double target) {
    ensure_initialized();
    while (status_.running() && time() < target) {
        if (!take_step(target)) {
            break;
        }
    }
    evaluate_extras();
    check_errors();
    return status_;
}

void Simulation::check_errors() {
    if (status_.failed()) {
        return;
    }
    if (lua_ && lua_->failed()) {
        fail(lua_->error());
    } else if (!eval_error_.empty()) {
        fail(eval_error_);
    }
}

const RunStatus& Simulation::advance_by(double dt) {
    ensure_initialized();
    return advance_to(time() + dt);
}

const RunStatus& Simulation::step() {
    ensure_initialized();
    if (status_.running()) {
        take_step(infinity);
    }
    evaluate_extras();
    check_errors();
    return status_;
}

double Simulation::threshold_time(const EndCondition& e) const {
    return e.phase_relative ? phase_start_ + e.time : e.time;
}

bool Simulation::take_step(double target) {
    if (steps_ >= model_->max_steps) {
        fail("the run took more than " + std::to_string(model_->max_steps) +
             " steps; raise run.max_steps if this is expected");
        return false;
    }
    const double now = time();
    double t_stop = target;
    auto consider = [&](const EndCondition& e) {
        if (e.has_time) {
            const double tt = threshold_time(e);
            if (tt > now && tt < t_stop) {
                t_stop = tt;
            }
        }
    };
    for (const EndCondition& e : program().ends) {
        consider(e);
    }
    for (const EndCondition& e : model_->stops) {
        consider(e);
    }
    for (const EventSpec& e : program().events) {
        consider(e.when);
    }
    for (const ControllerProgram& c : program().controllers) {
        const double next = controller_next_[static_cast<std::size_t>(c.id)];
        if (next > now && next < t_stop) {
            t_stop = next;
        }
    }
    // Stop exactly at kinks of time-dependent tables, rather than stepping across them.
    // The comparison is made on the absolute time, so that rounding in phase_start_ + b can
    // never give a stop time equal to the current time.
    const PhaseProgram& p = program();
    const auto next_after = [now](const std::vector<double>& list, double offset) {
        const auto it = std::upper_bound(list.begin(), list.end(), now,
                                         [offset](double t, double b) { return t < offset + b; });
        return it == list.end() ? infinity : offset + *it;
    };
    t_stop = std::min(t_stop, next_after(p.breakpoints_absolute, 0.0));
    t_stop = std::min(t_stop, next_after(p.breakpoints_relative, phase_start_));
    // A kink found in a step that was taken back.
    if (kink_stop_ > now && kink_stop_ < t_stop) {
        t_stop = kink_stop_;
    }
    // Kink indicators at the start of the step (the values are current here), and the state,
    // for taking the step back.
    if (!p.kinks.empty()) {
        kink_g_.resize(p.kinks.size());
        for (std::size_t i = 0; i < p.kinks.size(); ++i) {
            kink_g_[i] = values_[static_cast<std::size_t>(p.kinks[i])];
        }
        kink_y0_.assign(integrator_.y().begin(), integrator_.y().end());
    }
    if (keep_steps_) {
        step_values_ = values_;
    }
    const StepStatus s = integrator_.step(*this, t_stop);
    if (s != StepStatus::ok && ((lua_ && lua_->failed()) || !eval_error_.empty())) {
        fail(lua_ && lua_->failed() ? lua_->error() : eval_error_);
        return false;
    }
    if (s != StepStatus::ok) {
        fail(s == StepStatus::step_too_small
                 ? "the step size became too small at t = " + format_time(time()) +
                       " s; the motion may be singular, or a model may jump"
                 : "the state derivatives are not finite numbers at t = " +
                       format_time(integrator_.t()) + " s; check the models for divisions by zero");
        return false;
    }
    if (!(integrator_.t() > now)) {
        fail("internal error: a step made no progress at t = " + format_time(now) +
             " s; please report this with the configuration");
        return false;
    }
    if (!p.kinks.empty()) {
        // A step that crosses a kink is taken back and taken again to end just before it, so
        // that all its stages see the force on one side; a step of a few billionths of the
        // time then crosses the kink, where a jump in the force can do no harm, and the
        // integration goes on from just past it. A kink that the step back keeps finding
        // again (it should not) is stepped across after a few tries.
        constexpr int most_step_backs = 4;
        const double kink = first_kink(now, kink_g_);
        const double t1 = integrator_.t();
        const double margin = 1e-9 * std::max(1.0, std::abs(kink));
        if (kink < t1 && t1 - now > 4.0 * margin && kink_step_backs_ < most_step_backs) {
            take_step_back(now);
            kink_stop_ = kink - now > 2.0 * margin ? kink - margin : kink + margin;
            ++kink_step_backs_;
            return true;
        }
    }
    kink_step_backs_ = 0;
    if (integrator_.t() >= kink_stop_) {
        kink_stop_ = infinity;
    }
    ++steps_;
    after_step();
    return true;
}

double Simulation::first_kink(double t0, const std::vector<double>& g0) {
    const PhaseProgram& p = program();
    const double t1 = integrator_.t();
    double first = infinity;
    for (std::size_t i = 0; i < p.kinks.size(); ++i) {
        const auto slot = static_cast<std::size_t>(p.kinks[i]);
        const double a = g0[i];
        const double b = values_[slot];
        // An indicator that is exactly zero at the start gives no side to leave.
        if (a == 0.0 || !((a < 0.0 && b > 0.0) || (a > 0.0 && b < 0.0))) {
            continue;
        }
        // The root finder wants the indicator to rise through zero.
        const double sign = a < 0.0 ? 1.0 : -1.0;
        auto g = [&](double t) {
            interpolate_step(t, scratch_);
            evaluate_full(t, scratch_);
            return sign * values_[slot];
        };
        const double tolerance = 1e-12 * std::max(1.0, std::abs(t1));
        first = std::min(first, locate_crossing(g, t0, sign * a, t1, sign * b, true, tolerance));
    }
    if (values_moved_) {
        evaluate_full(t1, integrator_.y());
        values_moved_ = false;
    }
    if (!(first < t1) || !(first > t0)) {
        return infinity;
    }
    return first;
}

void Simulation::take_step_back(double t0) {
    integrator_.reset(t0, kink_y0_);
    evaluate_full(t0, kink_y0_);
    values_moved_ = false;
}

void Simulation::interpolate_step(double t, std::span<double> y) {
    if (!integrator_.has_step()) {
        std::copy(integrator_.y().begin(), integrator_.y().end(), y.begin());
        return;
    }
    // Completing the dense output may evaluate the model inside the step.
    values_moved_ = true;
    integrator_.prepare_interpolation(*this);
    integrator_.interpolate(t, y);
}

double Simulation::locate(const EndCondition& e, double t0, double g0, double t1, double g1) {
    const double tolerance = 1e-12 * std::max(1.0, std::abs(t1));
    auto g = [&](double t) {
        values_moved_ = true;
        interpolate_step(t, scratch_);
        evaluate_full(t, scratch_);
        return e.condition.value(values_);
    };
    if (e.condition.is_comparison()) {
        return locate_crossing(g, t0, g0, t1, g1, e.condition.strict(), tolerance);
    }
    return locate_switch([&](double t) { return e.condition.holds(g(t)); }, t0, t1, tolerance);
}

void Simulation::after_step() {
    const double t0 = integrator_.t_previous();
    const double t1 = integrator_.t();
    if (model_->attitude_index >= 0 && program().rotation) {
        const std::span<double> q =
            integrator_.mutable_y().subspan(static_cast<std::size_t>(model_->attitude_index), 4);
        normalized(Quat::load(q)).store(q);
    }
    if (keep_steps_) {
        // The step's dense output (DOP853 evaluates the model inside the step for it), and the
        // values at the new point again.
        kept_.push_back(KeptStep{integrator_.dense_step(*this), t1, step_values_, phase_,
                                 phase_start_});
        evaluate_full(t1, integrator_.y());
    }
    // The integrator's last evaluation was at the new point (the last stage of an FSAL method,
    // or the derivative evaluated after accepting a step), so only the output blocks remain.
    {
        EvalContext ctx{values_, cache_, &diagnostics_,
                        lua_.get(),     &eval_error_,  memory_, external_};
        for (const Block* b : program().output) {
            b->evaluate(ctx);
        }
    }
    values_moved_ = false;
    if (!range_ok()) {
        return;
    }

    // Find the earliest condition that became true in this step. Stops win ties.
    struct Hit {
        double t;
        int kind; // 0: phase end, 1: stop, 2: event
        int index;
    };
    // At the same time, events act first, then stops, then phase ends.
    auto rank = [](int kind) {
        return kind == 2 ? 3 : (kind == 1 ? 2 : 1);
    };
    bool found = false;
    Hit best{0.0, 0, 0};
    // Condition values at the new point, kept in reused buffers (no allocation per step).
    std::vector<double>& g1_ends = g1_ends_;
    std::vector<double>& g1_stops = g1_stops_;
    std::vector<double>& g1_events = g1_events_;
    const PhaseProgram& p = program();
    g1_ends.resize(p.ends.size());
    g1_stops.resize(model_->stops.size());
    g1_events.resize(p.events.size());
    for (std::size_t i = 0; i < p.events.size(); ++i) {
        g1_events[i] = p.events[i].when.condition.value(values_);
    }
    for (std::size_t i = 0; i < p.ends.size(); ++i) {
        g1_ends[i] = p.ends[i].condition.value(values_);
    }
    for (std::size_t i = 0; i < model_->stops.size(); ++i) {
        g1_stops[i] = model_->stops[i].condition.value(values_);
    }
    auto consider = [&](const EndCondition& e, double g0, double g1, int kind, int index) {
        const bool at_time = e.has_time && t1 == threshold_time(e);
        if (!at_time && !(!e.condition.holds(g0) && e.condition.holds(g1))) {
            return;
        }
        const double t = at_time ? t1 : locate(e, t0, g0, t1, g1);
        if (!found || t < best.t || (t == best.t && rank(kind) > rank(best.kind))) {
            best = Hit{t, kind, index};
            found = true;
        }
    };
    for (std::size_t i = 0; i < p.ends.size(); ++i) {
        consider(p.ends[i], ends_g_[i], g1_ends[i], 0, static_cast<int>(i));
    }
    for (std::size_t i = 0; i < model_->stops.size(); ++i) {
        consider(model_->stops[i], stops_g_[i], g1_stops[i], 1, static_cast<int>(i));
    }
    for (std::size_t i = 0; i < p.events.size(); ++i) {
        consider(p.events[i].when, events_g_[i], g1_events[i], 2, static_cast<int>(i));
    }

    const double t_end = found ? best.t : t1;
    if (keep_steps_ && !kept_.empty()) {
        kept_.back().end = t_end;
    }
    record_samples(t0, t_end);
    if (!status_.running()) {
        return;
    }
    // The sensitivities follow the step, while its dense output is still there.
    sensitivities_step(t0, t_end);
    if (found) {
        std::vector<double> y(static_cast<std::size_t>(model_->state_size));
        if (t_end == t1) {
            std::copy(integrator_.y().begin(), integrator_.y().end(), y.begin());
        } else {
            interpolate_step(t_end, y);
        }
        integrator_.reset(t_end, y);
        evaluate_full(t_end, y);
        if (!range_ok()) {
            return;
        }
        record_all(false);
        std::optional<detail::PendingSwitch> pending;
        if (sens_.active && best.kind != 1) {
            pending = sensitivities_before_switch(best.kind, best.index, t_end, y);
        }
        if (best.kind == 2) {
            fire_event(best.index);
        } else {
            end_phase(best.kind, best.index);
        }
        run_controllers();
        lua_after_step();
        if (pending) {
            sensitivities_after_switch(*pending);
        }
        return;
    }
    // No event: make the values current again if root finding or sampling moved them.
    if (values_moved_) {
        evaluate_full(t1, integrator_.y());
    }
    record_all(true);
    std::swap(ends_g_, g1_ends_);
    std::swap(stops_g_, g1_stops_);
    std::swap(events_g_, g1_events_);
    run_controllers();
    lua_after_step();
}

void Simulation::activate_controllers(double t) {
    std::vector<char> active(controller_active_.size(), 0);
    for (const ControllerProgram& c : program().controllers) {
        const auto id = static_cast<std::size_t>(c.id);
        active[id] = 1;
        if (!controller_active_[id]) {
            controller_next_[id] = t; // a controller that becomes active runs at once
        }
    }
    controller_active_ = std::move(active);
}

void Simulation::run_controllers() {
    const PhaseProgram& p = program();
    if (!status_.running() || p.controllers.empty()) {
        return;
    }
    const double now = time();
    action_changed_ = false;
    action_extras_fresh_ = false;
    action_stop_ = false;
    bool ran = false;
    // In order of name. Each sees what those before it assigned; values computed from those
    // assignments are updated once all have run.
    for (const ControllerProgram& c : p.controllers) {
        double& next = controller_next_[static_cast<std::size_t>(c.id)];
        if (!(next <= now)) {
            continue;
        }
        double delay = std::numeric_limits<double>::quiet_NaN();
        try {
            if (c.lua >= 0) {
                delay = lua_->act(c.lua, *this, true);
            } else {
                ActionContext context(*this);
                delay = c.controller->run(context);
            }
        } catch (const std::exception& e) {
            fail("controller '" + c.name + "' failed: " + e.what());
            return;
        }
        if (std::isnan(delay)) {
            delay = c.period;
        }
        if (!(delay > 0.0) || !std::isfinite(delay)) {
            fail("controller '" + c.name + "' asked to run again after " + format_time(delay) +
                 " s; that time must be positive and finite");
            return;
        }
        next = now + delay;
        ran = true;
        if (action_stop_) {
            break;
        }
    }
    if (!ran) {
        return;
    }
    if (action_changed_) {
        // The outputs jump, and hold until the controller runs again.
        ++epoch_;
        reset_here();
        if (!range_ok()) {
            return;
        }
        record_all(true);
    }
    if (action_stop_) {
        finish(action_stop_reason_);
        return;
    }
    if (action_changed_) {
        check_conditions_now();
    }
}

void Simulation::lua_after_step() {
    if (!status_.running() || program().lua_after_step < 0) {
        return;
    }
    if (lua_action(program().lua_after_step) && action_changed_) {
        record_all(false);
        check_conditions_now();
    }
}

bool Simulation::lua_action(int function) {
    action_changed_ = false;
    action_extras_fresh_ = false;
    action_stop_ = false;
    try {
        lua_->act(function, *this);
    } catch (const Error& e) {
        fail(e.what());
        return false;
    }
    if (action_changed_) {
        // Assignments take effect as one jump, as with one-time assignments.
        ++epoch_;
        reset_here();
        if (!range_ok()) {
            return false;
        }
    }
    if (action_stop_) {
        finish(action_stop_reason_);
        return false;
    }
    return status_.running();
}

std::string Simulation::name_of(const VarRef& r) const {
    return r.size == 1 ? model_->vars.name_of_slot(r.offset) : model_->vars[r.variable].name;
}

std::span<const double> Simulation::action_read(const VarRef& r) {
    if (!action_extras_fresh_) {
        evaluate_extras();
        action_extras_fresh_ = true;
    }
    const PhaseProgram& p = program();
    for (int k = 0; k < r.size; ++k) {
        if (p.available[static_cast<std::size_t>(r.offset + k)] == 0) {
            check_available(r, name_of(r)); // throws with the reason
        }
    }
    return std::span<const double>(values_).subspan(static_cast<std::size_t>(r.offset),
                                                    static_cast<std::size_t>(r.size));
}

void Simulation::action_write(const VarRef& r, std::span<const double> v) {
    if (static_cast<int>(v.size()) != r.size) {
        throw Error("'" + name_of(r) + "' takes " + std::to_string(r.size) + " values, not " +
                    std::to_string(v.size()));
    }
    const VariableInfo& info = model_->vars[r.variable];
    if (info.origin != Origin::stored || r.offset == model_->time_slot ||
        r.offset == model_->phase_time_slot) {
        throw Error("'" + name_of(r) + "' is " + std::string(to_string(info.origin)) +
                    " and cannot be assigned; only stored variables ({\"initial\": ...}) can");
    }
    for (int k = 0; k < r.size; ++k) {
        values_[static_cast<std::size_t>(r.offset + k)] = v[static_cast<std::size_t>(k)];
    }
    action_changed_ = true;
}

void Simulation::action_stop(const std::string& reason) {
    action_stop_ = true;
    action_stop_reason_ = reason;
}

void Simulation::apply(const std::vector<Assignment>& assignments) {
    if (assignments.empty()) {
        return;
    }
    // Every right-hand side sees the values from before any assignment.
    evaluate_extras();
    std::vector<double> results;
    for (const Assignment& a : assignments) {
        for (const Expression& e : a.values) {
            results.push_back(e.evaluate(values_));
        }
    }
    std::size_t k = 0;
    for (const Assignment& a : assignments) {
        for (int slot : a.slots) {
            values_[static_cast<std::size_t>(slot)] = results[k++];
        }
    }
    ++epoch_;
}

void Simulation::reset_here() {
    const std::vector<double> y = state_vector();
    integrator_.reset(time(), y);
    evaluate_full(time(), y);
}

void Simulation::fire_event(int index) {
    const EventSpec& ev = program().events[static_cast<std::size_t>(index)];
    const std::string text = ev.message.empty()
                                 ? "event '" + ev.name + "': \"" + ev.when.condition.text() + "\""
                                 : ev.message;
    if (ev.ends_run && ev.set.empty() && ev.lua < 0) {
        finish(text);
        return;
    }
    if (!ev.ends_run) {
        log(text);
    }
    if (!ev.set.empty()) {
        apply(ev.set);
        reset_here();
        if (!range_ok()) {
            return;
        }
        record_all(false);
    }
    if (ev.lua >= 0) {
        if (!lua_action(ev.lua)) {
            return;
        }
        if (action_changed_) {
            record_all(false);
        }
    }
    if (ev.ends_run) {
        // After its assignments and its Lua function, unless they ended the run already.
        if (status_.running()) {
            finish(text);
        }
        return;
    }
    check_conditions_now();
}

void Simulation::record_releases(const PhaseProgram& next, double t) {
    evaluate_extras();
    const Model& m = *model_;
    const std::span<const double> v = values_;
    auto vec = [&](std::string_view name) {
        return Vec3::load(v.subspan(m.vars.resolve(name, "").offset));
    };
    const Vec3 r_cm = vec("state.position");
    const Vec3 v_cm = vec("state.velocity");
    const Mat3 c_int_body = Mat3::load(v.subspan(m.vars.resolve("body.c_int_body", "").offset));
    const Vec3 center_of_mass = vec("vehicle.center_of_mass");
    const Vec3 launch_fixed = vec("launch.position_fixed");
    const double launch_azimuth = v[static_cast<std::size_t>(
        m.vars.resolve("launch.azimuth", "").offset)];
    // The body's rotation relative to the central body (zero in 3-DOF phases).
    const Vec3 w_earth = vec("body.angular_velocity_earth");
    const IntegrationFrameMotion motion = frame_motion(t);
    const bool flat = m.frames.flat();
    // The velocity of the centre of mass relative to the central body, integration frame.
    const Vec3 v_ground = (flat || m.frames.frame == IntegrationFrame::fixed)
                              ? v_cm
                              : v_cm - cross(motion.omega, r_cm);
    const Mat3 c_fixed_int = transpose(motion.c_int_fixed);
    for (const ReleaseSpec& r : next.releases) {
        const Vec3 position = r.at_center_of_mass
                                  ? center_of_mass
                                  : Vec3{r.position[0].evaluate(v), r.position[1].evaluate(v),
                                         r.position[2].evaluate(v)};
        // The released body's centre of mass, and its velocity as a point of the vehicle.
        const Vec3 d = c_int_body * (position - center_of_mass);
        const Vec3 r_fixed = c_fixed_int * (r_cm + d);
        const Vec3 v_fixed = c_fixed_int * (v_ground + cross(c_int_body * w_earth, d));
        json state = json::object();
        Mat3 c_fixed_local = Mat3::identity();
        if (flat) {
            state["position"] = {{"local",
                                  {{"north", r_fixed.x}, {"east", r_fixed.y}, {"altitude", -r_fixed.z}}}};
        } else {
            const Geodetic g = fixed_to_geodetic(r_fixed, m.frames.body.ellipsoid);
            state["position"] = {{"geodetic",
                                  {{"latitude", g.latitude},
                                   {"longitude", g.longitude},
                                   {"altitude", g.altitude}}}};
            c_fixed_local = c_fixed_ned(g.latitude, g.longitude);
        }
        const Vec3 v_ned = transpose(c_fixed_local) * v_fixed;
        state["velocity"] = {{"ned", {v_ned.x, v_ned.y, v_ned.z}}};
        const Quat q = from_matrix(transpose(c_fixed_local) * c_fixed_int * c_int_body);
        state["attitude"] = {{"quaternion", {q.w, q.x, q.y, q.z}}};
        state["angular_velocity"] = {{"earth", {w_earth.x, w_earth.y, w_earth.z}}};
        // The vehicle's launch point and azimuth, so that the released body's launch.*
        // variables are measured from where the flight began.
        json launch_position;
        if (flat) {
            launch_position = {{"local",
                                {{"north", launch_fixed.x},
                                 {"east", launch_fixed.y},
                                 {"altitude", -launch_fixed.z}}}};
        } else {
            const Geodetic g = fixed_to_geodetic(launch_fixed, m.frames.body.ellipsoid);
            launch_position = {{"geodetic",
                                {{"latitude", g.latitude},
                                 {"longitude", g.longitude},
                                 {"altitude", g.altitude}}}};
        }
        state["launch"] = {{"position", launch_position}, {"azimuth", launch_azimuth}};

        json record = json::object();
        record["name"] = r.name;
        record["phase"] = next.name;
        record["time"] = t;
        if (m.frames.epoch) {
            const Epoch& e = *m.frames.epoch;
            record["epoch"] = e.scales ? format_date(e.tt.plus_seconds(t), TimeScale::tt, 9)
                                       : format_date(e.utc.plus_seconds(t), TimeScale::utc, 9);
        }
        if (!r.vehicle.empty()) {
            record["vehicle"] = r.vehicle;
        }
        if (!r.profile.empty()) {
            record["profile"] = r.profile;
        }
        json parameters = json::object();
        for (const auto& [name, value] : r.parameters) {
            parameters[name] = value.evaluate(v);
        }
        record["parameters"] = parameters;
        record["initial_state"] = state;
        releases_.push_back(std::move(record));
        log("released '" + r.name + "'");
    }
}

void Simulation::take_over_attitude() {
    // The attitude the rule gave in the phase being left becomes the integrated attitude, and
    // the body starts without rotation relative to the central body.
    evaluate_extras();
    const VarRef c = model_->vars.resolve("body.c_int_body", "");
    if (program().available[static_cast<std::size_t>(c.offset)] == 0) {
        return;
    }
    const Mat3 c_int_body = Mat3::load(values_.data() + c.offset);
    const int q = model_->vars.resolve("state.attitude", "").offset;
    from_matrix(c_int_body).store(values_.data() + q);
    const Vec3 omega = frame_motion(time()).omega;
    const int w = model_->vars.resolve("state.angular_velocity", "").offset;
    transpose_times(c_int_body, omega).store(values_.data() + w);
    ++epoch_;
}

IntegrationFrameMotion Simulation::frame_motion(double t) {
    return integration_frame_motion(model_->frames, t, frame_memory_);
}

void Simulation::constrain_velocity(double t) {
    // On entering a rail or held phase, the velocity relative to the central body is put along
    // the rail (or to zero), so that the constrained motion starts consistently.
    const PhaseProgram& p = program();
    if (p.motion == MotionKind::free) {
        return;
    }
    const FrameSetup& f = model_->frames;
    const IntegrationFrameMotion motion = frame_motion(t);
    // In a body-fixed frame the velocity is already relative to the body.
    const Vec3 w = (!f.flat() && f.frame == IntegrationFrame::inertial) ? motion.omega : Vec3{};
    const int pos = model_->vars.resolve("state.position", "").offset;
    const int vel = model_->vars.resolve("state.velocity", "").offset;
    const int dir = model_->vars.resolve("launch.direction_fixed", "").offset;
    const Vec3 r = Vec3::load(values_.data() + pos);
    const Vec3 v_rel = Vec3::load(values_.data() + vel) - cross(w, r);
    Vec3 kept{};
    if (p.motion == MotionKind::rail) {
        const Vec3 d = normalized(motion.c_int_fixed * Vec3::load(values_.data() + dir));
        kept = std::max(0.0, dot(v_rel, d)) * d;
    }
    (kept + cross(w, r)).store(values_.data() + vel);
}

void Simulation::end_phase(int kind, int index) {
    if (kind == 1) {
        const EndCondition& e = model_->stops[static_cast<std::size_t>(index)];
        finish("stop condition \"" + e.condition.text() + "\"");
        return;
    }
    const EndCondition& e = program().ends[static_cast<std::size_t>(index)];
    log("phase '" + phase() + "' ended: \"" + e.condition.text() + "\"");
    if (program().lua_at_end >= 0 && !lua_action(program().lua_at_end)) {
        return;
    }
    if (e.next < 0) {
        finish("phase '" + phase() + "' ended the run");
        return;
    }
    enter_phase(e.next, time());
}

void Simulation::enter_phase(int index, double t) {
    const long long entry = ++phase_entries_;
    if (t == last_entry_time_) {
        if (++entries_at_same_time_ > 1000) {
            fail("the phases keep changing at t = " + format_time(t) +
                 " s without time advancing; check the end conditions for a loop");
            return;
        }
    } else {
        last_entry_time_ = t;
        entries_at_same_time_ = 0;
    }
    const PhaseProgram& next = model_->phases[static_cast<std::size_t>(index)];
    const bool first = !entered_once_;
    entered_once_ = true;
    // Released bodies, with the values from before the phase began.
    if (!next.releases.empty()) {
        record_releases(next, t);
    }
    if (!first && next.rotation && !program().rotation) {
        take_over_attitude();
    }
    // One-time assignments, evaluated with the values from before the phase began.
    if (!next.at_start.empty()) {
        apply(next.at_start);
    }
    phase_ = index;
    phase_start_ = t;
    ++epoch_;
    activate_controllers(t);
    const PhaseProgram& p = program();
    constrain_velocity(t);
    const std::vector<double> y = state_vector();
    for (const auto& [slot, value] : p.constants) {
        values_[static_cast<std::size_t>(slot)] = value;
    }
    for (int slot : p.zero_slots) {
        values_[static_cast<std::size_t>(slot)] = 0.0;
    }
    diagnostics_.clear();
    {
        EvalContext ctx{values_, cache_, &diagnostics_,
                        lua_.get(),     &eval_error_,  memory_, external_};
        for (const Block* b : p.entry) {
            b->evaluate(ctx);
        }
    }
    if (!range_ok()) {
        return;
    }
    const bool same_method = integrator_ready_ && &integrator_.method() == p.method &&
                             integrator_.settings().rtol == p.integrator.rtol &&
                             integrator_.settings().atol == p.integrator.atol &&
                             integrator_.settings().step == p.integrator.step &&
                             integrator_.settings().max_step == p.integrator.max_step &&
                             integrator_atol_ == p.atol && integrator_rtol_ == p.rtol;
    if (!same_method) {
        if (integrator_ready_) {
            rejected_before_ += integrator_.rejected_steps();
            evaluations_before_ += integrator_.evaluations();
        }
        integrator_ = RungeKutta(*p.method, p.integrator, model_->state_size);
        if (!p.atol.empty()) {
            integrator_.set_tolerances(p.atol, p.rtol);
        }
        integrator_atol_ = p.atol;
        integrator_rtol_ = p.rtol;
        integrator_ready_ = true;
    }
    integrator_.reset(t, y);
    evaluate_full(t, y);
    log("phase '" + p.name + "' started");
    if (!range_ok()) {
        return;
    }
    // Events that also count when the run starts in their condition: the vehicle's envelope.
    if (first) {
        for (const EventSpec& e : p.events) {
            if (e.fires_at_start && e.when.condition.holds(e.when.condition.value(values_))) {
                if (e.ends_run) {
                    finish(e.message);
                    return;
                }
                log(e.message);
            }
        }
    }
    if (p.lua_at_start >= 0 && !lua_action(p.lua_at_start)) {
        return;
    }
    start_recorders();
    record_all(false);
    check_conditions_now();
    // Unless the phase already ended and another began.
    if (phase_entries_ == entry) {
        run_controllers();
    }
}

void Simulation::check_conditions_now() {
    const PhaseProgram& p = program();
    ends_g_.clear();
    stops_g_.clear();
    events_g_.clear();
    for (const EventSpec& e : p.events) {
        events_g_.push_back(e.when.condition.value(values_));
    }
    for (const EndCondition& e : p.ends) {
        ends_g_.push_back(e.condition.value(values_));
    }
    for (const EndCondition& e : model_->stops) {
        stops_g_.push_back(e.condition.value(values_));
    }
    for (std::size_t i = 0; i < model_->stops.size(); ++i) {
        if (model_->stops[i].condition.holds(stops_g_[i])) {
            end_phase(1, static_cast<int>(i));
            return;
        }
    }
    for (std::size_t i = 0; i < p.ends.size(); ++i) {
        if (p.ends[i].condition.holds(ends_g_[i])) {
            end_phase(0, static_cast<int>(i));
            return;
        }
    }
}

void Simulation::finish(const std::string& message) {
    status_.code = RunStatus::Code::finished;
    status_.message = message;
    log("end: " + message);
}

void Simulation::fail(const std::string& message) {
    status_.code = RunStatus::Code::failed;
    status_.message = message;
    log("failed: " + message);
}

void Simulation::log(const std::string& text) {
    LogEntry entry{time(), initialized_ ? phase() : std::string{}, text, {}};
    if (!snapshot_.empty()) {
        evaluate_extras();
        for (const VarRef& r : snapshot_) {
            for (int k = 0; k < r.size; ++k) {
                entry.values.push_back(values_[static_cast<std::size_t>(r.offset + k)]);
            }
        }
    }
    log_.push_back(std::move(entry));
}

std::vector<std::string> Simulation::state_names() const {
    std::vector<std::string> out;
    for (const StateEntry& s : model_->states) {
        for (int k = 0; k < s.size; ++k) {
            out.push_back(model_->vars.name_of_slot(s.offset + k));
        }
    }
    return out;
}

std::vector<double> Simulation::state() const {
    return state_vector();
}

void Simulation::set_state(std::span<const double> y) {
    if (static_cast<int>(y.size()) != model_->state_size) {
        throw Error("the state has " + std::to_string(model_->state_size) + " values, not " +
                    std::to_string(y.size()));
    }
    if (!status_.running()) {
        throw Error("the run has ended; the state can no longer be assigned");
    }
    std::size_t k = 0;
    for (const StateEntry& s : model_->states) {
        for (int i = 0; i < s.size; ++i) {
            values_[static_cast<std::size_t>(s.offset + i)] = y[k++];
        }
    }
    ++epoch_;
    reset_here();
    if (range_ok()) {
        check_conditions_now();
    }
    evaluate_extras();
}

std::vector<double> Simulation::derivative() {
    const std::vector<double> y = state_vector();
    return derivative(time(), y);
}

std::vector<double> Simulation::derivative(double t, std::span<const double> y) {
    if (static_cast<int>(y.size()) != model_->state_size) {
        throw Error("the state has " + std::to_string(model_->state_size) + " values, not " +
                    std::to_string(y.size()));
    }
    const double now = time();
    const std::vector<double> here = state_vector();
    std::vector<double> dydt(y.size());
    derivatives(t, y, dydt);
    // Leave the values as they were.
    evaluate_full(now, here);
    evaluate_extras();
    return dydt;
}

void Simulation::restart(double t, std::string_view phase_name) {
    const int index = model_->phase_index(phase_name);
    if (index < 0) {
        std::vector<std::string> names;
        for (const PhaseProgram& p : model_->phases) {
            names.push_back(p.name);
        }
        throw Error("there is no phase named '" + std::string(phase_name) + "'." +
                    did_you_mean(phase_name, names));
    }
    status_ = RunStatus{};
    values_[static_cast<std::size_t>(model_->time_slot)] = t;
    controller_active_.assign(controller_active_.size(), 0);
    log("restart");
    enter_phase(index, t);
    evaluate_extras();
}

void Simulation::set_snapshot_variables(const std::vector<std::string>& names) {
    std::vector<VarRef> refs;
    for (const std::string& n : names) {
        refs.push_back(var(n));
    }
    snapshot_ = std::move(refs);
    snapshot_names_ = names;
}

// ---------------------------------------------------------------------------------------------
// Recording

void Simulation::start_recorders() {
    for (std::size_t r = 0; r < model_->recorders.size(); ++r) {
        sample_origin_[r] = time();
        sample_count_[r] = 0;
    }
}

void Simulation::record_row(std::size_t r) {
    const double t = time();
    if (last_row_time_[r] == t && last_row_epoch_[r] == epoch_) {
        return;
    }
    const RecorderSpec& spec = model_->recorders[r];
    Recording& rec = recordings_[r];
    for (std::size_t c = 0; c < spec.slots.size(); ++c) {
        const double v = values_[static_cast<std::size_t>(spec.slots[c])];
        const Conversion& to = spec.conversions[c];
        rec.data[c].push_back(to.identity() ? v : to(v));
    }
    last_row_time_[r] = t;
    last_row_epoch_[r] = epoch_;
}

void Simulation::record_all(bool every_step_only) {
    for (std::size_t r = 0; r < model_->recorders.size(); ++r) {
        const RecorderPhase& rp = model_->recorders[r].phases[static_cast<std::size_t>(phase_)];
        if (rp.active && (!every_step_only || rp.interval == 0.0)) {
            record_row(r);
        }
    }
}

void Simulation::record_samples(double t0, double t_end) {
    for (std::size_t r = 0; r < model_->recorders.size(); ++r) {
        const RecorderPhase& rp = model_->recorders[r].phases[static_cast<std::size_t>(phase_)];
        if (!rp.active || rp.interval <= 0.0) {
            continue;
        }
        while (true) {
            const double next =
                sample_origin_[r] + static_cast<double>(sample_count_[r] + 1) * rp.interval;
            if (next > t_end) {
                break;
            }
            ++sample_count_[r];
            if (next <= t0) {
                continue;
            }
            values_moved_ = true;
            interpolate_step(next, scratch_);
            evaluate_full(next, scratch_);
            if (!range_ok()) {
                return;
            }
            record_row(r);
        }
    }
}

std::vector<std::string> Simulation::recorder_names() const {
    std::vector<std::string> out;
    for (const RecorderSpec& r : model_->recorders) {
        out.push_back(r.name);
    }
    return out;
}

const Recording& Simulation::results(std::string_view recorder) const {
    for (const Recording& r : recordings_) {
        if (r.name == recorder) {
            return r;
        }
    }
    throw Error("there is no recorder named '" + std::string(recorder) + "'." +
                did_you_mean(recorder, recorder_names()));
}

std::string Simulation::recording(std::string_view recorder, FileFormat format) const {
    return encode(recording_table(*this, recorder), format);
}

void Simulation::write_recording(std::string_view recorder, const std::string& path) const {
    write_binary_file(path, recording(recorder, format_of(path)));
}

std::string Simulation::csv(std::string_view recorder) const {
    return recording(recorder, FileFormat::csv);
}

// ---------------------------------------------------------------------------------------------
// Access

VarRef Simulation::var(std::string_view name) const {
    try {
        return model_->vars.resolve(name, "");
    } catch (const ConfigError& e) {
        throw Error(e.message());
    }
}

double Simulation::get(std::string_view name) const {
    const VarRef r = var(name);
    if (r.size != 1) {
        throw Error("'" + std::string(name) + "' has " + std::to_string(r.size) +
                    " values; use get_values, or name one component");
    }
    check_available(r, name);
    return values_[static_cast<std::size_t>(r.offset)];
}

std::vector<double> Simulation::get_values(std::string_view name) const {
    const VarRef r = var(name);
    check_available(r, name);
    return {values_.begin() + r.offset, values_.begin() + r.offset + r.size};
}

void Simulation::set(std::string_view name, double value) {
    set_values(name, {value});
}

void Simulation::set_values(std::string_view name, std::span<const double> values) {
    ensure_initialized();
    const VarRef r = var(name);
    const VariableInfo& info = model_->vars[r.variable];
    if (info.origin != Origin::stored || r.offset == model_->time_slot ||
        r.offset == model_->phase_time_slot) {
        throw Error(
            "'" + std::string(name) + "' is " + std::string(to_string(info.origin)) +
            " and cannot be assigned. Change the configuration instead, or declare it as stored "
            "({\"initial\": ...}).");
    }
    if (static_cast<int>(values.size()) != r.size) {
        throw Error("'" + std::string(name) + "' takes " + std::to_string(r.size) +
                    " values, not " + std::to_string(values.size()));
    }
    if (!status_.running()) {
        throw Error("the run has ended; values can no longer be assigned");
    }
    for (int k = 0; k < r.size; ++k) {
        values_[static_cast<std::size_t>(r.offset + k)] = values[static_cast<std::size_t>(k)];
    }
    const std::vector<double> y = state_vector();
    integrator_.reset(time(), y);
    evaluate_full(time(), y);
    if (range_ok()) {
        check_conditions_now();
    }
    evaluate_extras();
}

const json& Simulation::provenance() const noexcept {
    return model_->provenance;
}

json Simulation::resolved_config(std::string_view phase) const {
    if (phase.empty()) {
        return model_->resolved;
    }
    for (const json& p : model_->resolved.at("phases")) {
        if (p.at("name").get<std::string>() == phase) {
            return p;
        }
    }
    std::vector<std::string> names;
    for (const PhaseProgram& p : model_->phases) {
        names.push_back(p.name);
    }
    throw Error("there is no phase named '" + std::string(phase) + "'." +
                did_you_mean(phase, names));
}

RunStatistics Simulation::statistics() const noexcept {
    RunStatistics s;
    s.steps = steps_;
    s.rejected_steps = rejected_before_ + (integrator_ready_ ? integrator_.rejected_steps() : 0);
    s.evaluations = evaluations_before_ + (integrator_ready_ ? integrator_.evaluations() : 0);
    return s;
}

} // namespace flukt
