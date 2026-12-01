// The sensitivities of a run (docs/analysis.md): the state transition matrix and the
// sensitivities to parameters, carried along the run.
//
// Between switches, M = [Phi S] follows dM/dt = A M + [0 B_p], with A and B_p the Jacobians of
// the minimal state's rate by the state and by the parameters. It is integrated across each
// accepted step by the run's own Runge-Kutta method, with the Jacobians from central
// differences at the stage times, where the step's dense output gives the state; the run's own
// steps do not change. At an event or the end of a phase, the state may jump, x+ = h(x-), and
// its rate may change from f- to f+. If the switch's time t_s depends on the state, a
// perturbed run switches at another time, and
//   dx+ = H dx- + H_p dp - (f+ - H f-) dt_s,   dt_s = d dx- + d_p dp
// (the saltation matrix), with H = dh/dx and d the gradient of the switching time: from the
// condition's gradient for a comparison, and by locating the switch for perturbed states for
// other conditions.

#include "analysis_internal.hpp"

#include <flukt/core/error.hpp>
#include <flukt/sim/analysis.hpp>
#include <flukt/sim/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>

namespace flukt {

using namespace analysis;

namespace {

double step_for(double value) {
    return 1e-6 * std::max(std::abs(value), 1.0);
}

/// Writes a derivative as column j of m.
void put_column(Matrix& m, std::size_t j, const std::vector<double>& column) {
    for (std::size_t i = 0; i < column.size(); ++i) {
        m(i, j) = column[i];
    }
}

std::string number(double v) {
    std::ostringstream s;
    s.precision(10);
    s << v;
    return s.str();
}

} // namespace

// ---------------------------------------------------------------------------------------------
// Evaluation away from the run's point

void Simulation::analysis_evaluate(double t, const std::vector<double>& y, bool full) {
    const std::string before = eval_error_;
    if (full) {
        evaluate_full(t, y);
    } else {
        load_state(t, y);
        diagnostics_.clear();
        EvalContext ctx{values_, cache_, &diagnostics_,
                        lua_.get(),     &eval_error_,  memory_, external_};
        for (const Block* b : program().derivative) {
            b->evaluate(ctx);
        }
    }
    std::string why;
    if (lua_ && lua_->failed()) {
        why = lua_->error();
    } else if (eval_error_ != before) {
        why = eval_error_;
    } else if (diagnostics_.outside != nullptr) {
        why = diagnostics_.outside->explain_outside(values_, model_->vars);
        if (why.empty()) {
            why = "a table was looked up outside its range in " + diagnostics_.outside->label();
        }
    }
    if (!why.empty()) {
        if (lua_) {
            lua_->clear_error();
        }
        eval_error_ = before;
        throw Error(why);
    }
}

std::vector<double> Simulation::analysis_rates() const {
    const PhaseProgram& p = program();
    std::vector<double> f(static_cast<std::size_t>(model_->state_size), 0.0);
    std::size_t k = 0;
    for (std::size_t i = 0; i < model_->states.size(); ++i) {
        const int rate = p.rate_offsets[i];
        for (int j = 0; j < model_->states[i].size; ++j) {
            f[k++] = rate >= 0 ? values_[static_cast<std::size_t>(rate + j)] : 0.0;
        }
    }
    return f;
}

// ---------------------------------------------------------------------------------------------
// Starting and reading

void Simulation::start_sensitivities(const std::vector<std::string>& parameters) {
    ensure_initialized();
    if (!status_.running()) {
        throw Error("sensitivities: the run has ended");
    }
    SensitivityState s;
    s.active = true;
    s.start_time = time();
    for (const Coordinate& c : coordinates(*model_, program(), nullptr)) {
        s.states.push_back(c.name);
    }
    std::vector<std::string> names;
    try {
        names = model_->column_names(parameters);
    } catch (const Error& e) {
        throw Error(std::string("sensitivities: parameters: ") + e.what());
    }
    for (const std::string& n : names) {
        const VarRef r = var(n);
        const VariableInfo& info = model_->vars[r.variable];
        if (info.origin != Origin::stored || r.offset == model_->time_slot ||
            r.offset == model_->phase_time_slot) {
            throw Error("sensitivities: parameters: '" + n + "' is " +
                        std::string(to_string(info.origin)) +
                        "; parameters must be stored variables ({\"initial\": ...})");
        }
        if (std::find(s.parameters.begin(), s.parameters.end(), n) != s.parameters.end()) {
            throw Error("sensitivities: parameters: '" + n + "' is named twice");
        }
        s.parameters.push_back(n);
        s.parameter_slots.push_back(r.offset);
        s.parameter_values.push_back(values_[static_cast<std::size_t>(r.offset)]);
    }
    const std::size_t n = s.states.size();
    s.held.assign(s.parameters.size(), 1);
    s.m = Matrix(n, n + s.parameters.size());
    for (std::size_t i = 0; i < n; ++i) {
        s.m(i, i) = 1.0;
    }
    sens_ = std::move(s);
}

Sensitivities Simulation::sensitivities() const {
    if (!sens_.active) {
        throw Error("sensitivities: they were not started; call start_sensitivities, or set "
                    "\"sensitivities\" under \"run\"");
    }
    Sensitivities out;
    out.start_time = sens_.start_time;
    out.time = time();
    out.states = sens_.states;
    out.parameters = sens_.parameters;
    out.notes = sens_.notes;
    const std::size_t n = sens_.states.size();
    const std::size_t np = sens_.parameters.size();
    out.state_transition = Matrix(n, n);
    out.parameter_sensitivity = Matrix(n, np);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = 0; j < n; ++j) {
            out.state_transition(i, j) = sens_.m(i, j);
        }
        for (std::size_t k = 0; k < np; ++k) {
            out.parameter_sensitivity(i, k) = sens_.m(i, n + k);
        }
    }
    return out;
}

// ---------------------------------------------------------------------------------------------
// Between switches

void Simulation::sensitivity_jacobians(double t, std::vector<double> y, Matrix& a, Matrix& bp) {
    const std::vector<Coordinate> all = coordinates(*model_, program(), nullptr);
    const int qa = model_->attitude_index;
    if (qa >= 0) {
        normalized(Quat::load(y.data() + qa)).store(y.data() + qa);
    }
    const std::size_t n = all.size();
    const std::size_t np = sens_.parameters.size();
    analysis_evaluate(t, y, false);
    const std::vector<double> f0 = analysis_rates();
    const Vec3 omega0 =
        qa >= 0 ? body_rate(Quat::load(y.data() + qa), Quat::load(f0.data() + qa)) : Vec3{};
    // The rates of the minimal state after an evaluation at yy, the rotations measured from
    // the attitude at y turning at omega0.
    auto rates = [&](const std::vector<double>& yy, const Vec3& theta) {
        const std::vector<double> f = analysis_rates();
        Vec3 theta_rate{};
        if (qa >= 0) {
            const Vec3 w = body_rate(Quat::load(yy.data() + qa), Quat::load(f.data() + qa));
            theta_rate =
                jr_inverse_times(theta, w - rotate(conjugate(rotation_quaternion(theta)), omega0));
        }
        std::vector<double> out(n);
        for (std::size_t i = 0; i < n; ++i) {
            out[i] = all[i].rotation ? at(theta_rate, all[i].axis)
                                     : f[static_cast<std::size_t>(all[i].index)];
        }
        return out;
    };
    a = Matrix(n, n);
    bp = Matrix(n, np);
    std::vector<double> column, error;
    for (std::size_t j = 0; j < n; ++j) {
        const Coordinate& c = all[j];
        differentiate(
            [&](double dx) {
                std::vector<double> yy = y;
                Vec3 theta{};
                if (c.rotation) {
                    at(theta, c.axis) = dx;
                    (Quat::load(y.data() + c.index) * rotation_quaternion(theta))
                        .store(yy.data() + c.index);
                } else {
                    yy[static_cast<std::size_t>(c.index)] += dx;
                }
                analysis_evaluate(t, yy, false);
                return rates(yy, theta);
            },
            default_steps(c.rotation ? 0.0 : y[static_cast<std::size_t>(c.index)]), column, error);
        put_column(a, j, column);
    }
    for (std::size_t k = 0; k < np; ++k) {
        double& p = values_[static_cast<std::size_t>(sens_.parameter_slots[k])];
        const double value = p;
        try {
            differentiate(
                [&](double dp) {
                    p = value + dp;
                    analysis_evaluate(t, y, false);
                    return rates(y, {});
                },
                default_steps(value), column, error);
        } catch (...) {
            p = value;
            throw;
        }
        p = value;
        put_column(bp, k, column);
    }
}

void Simulation::sensitivities_step(double t0, double t1) {
    if (!sens_.active || !(t1 > t0)) {
        return;
    }
    // Parameters that something assigned since the last look no longer follow their start.
    for (std::size_t k = 0; k < sens_.parameters.size(); ++k) {
        const double v = values_[static_cast<std::size_t>(sens_.parameter_slots[k])];
        if (v != sens_.parameter_values[k]) {
            sens_.held[k] = 0;
            sens_.parameter_values[k] = v;
        }
    }
    const std::vector<double> saved = values_;
    const std::string saved_error = eval_error_;
    const ButcherTableau& tab = integrator_.method();
    const double h = t1 - t0;
    const std::size_t n = sens_.m.rows();
    const std::size_t cols = sens_.m.cols();
    const auto stages = static_cast<std::size_t>(tab.stages);
    std::vector<Matrix> k(stages);
    std::vector<double> y(static_cast<std::size_t>(model_->state_size));
    // Jacobians by stage time; methods often have several stages at the same time.
    std::vector<std::pair<double, std::pair<Matrix, Matrix>>> cache;
    try {
        for (std::size_t i = 0; i < stages; ++i) {
            const double ti = t0 + tab.c[i] * h;
            const std::pair<Matrix, Matrix>* jac = nullptr;
            for (const auto& entry : cache) {
                if (entry.first == ti) {
                    jac = &entry.second;
                }
            }
            if (jac == nullptr) {
                if (ti == integrator_.t()) {
                    std::copy(integrator_.y().begin(), integrator_.y().end(), y.begin());
                } else {
                    interpolate_step(ti, y);
                }
                Matrix a, bp;
                sensitivity_jacobians(ti, y, a, bp);
                cache.emplace_back(ti, std::pair{std::move(a), std::move(bp)});
                jac = &cache.back().second;
            }
            Matrix mi = sens_.m;
            for (std::size_t j = 0; j < i; ++j) {
                const double aij = tab.a[i * stages + j];
                if (aij != 0.0) {
                    mi = mi + (h * aij) * k[j];
                }
            }
            k[i] = jac->first * mi;
            for (std::size_t p = 0; p < sens_.parameters.size(); ++p) {
                if (sens_.held[p] != 0) {
                    for (std::size_t r = 0; r < n; ++r) {
                        k[i](r, n + p) += jac->second(r, p);
                    }
                }
            }
        }
        Matrix next = sens_.m;
        for (std::size_t i = 0; i < stages; ++i) {
            if (tab.b[i] != 0.0) {
                next = next + (h * tab.b[i]) * k[i];
            }
        }
        (void)cols;
        sens_.m = std::move(next);
    } catch (const Error& e) {
        // The run goes on; its sensitivities cannot.
        sens_.notes.push_back("the sensitivities stopped at " + number(t0) +
                              " s: the model cannot be evaluated near the motion: " + e.what());
        sens_.active = false;
    }
    values_ = saved;
    eval_error_ = saved_error;
}

// ---------------------------------------------------------------------------------------------
// Switches

std::vector<double> Simulation::jump_map(int kind, int index, double t,
                                         const std::vector<double>& y) {
    const std::vector<double> saved = values_;
    const long long saved_epoch = epoch_;
    const int saved_phase = phase_;
    std::vector<double> out;
    try {
        analysis_evaluate(t, y);
        evaluate_extras();
        if (kind == 2) {
            apply(program().events[static_cast<std::size_t>(index)].set);
        } else if (kind == 0) {
            const EndCondition& e = program().ends[static_cast<std::size_t>(index)];
            if (e.next >= 0) {
                const PhaseProgram& next = model_->phases[static_cast<std::size_t>(e.next)];
                if (next.rotation && !program().rotation) {
                    take_over_attitude();
                }
                apply(next.at_start);
                phase_ = e.next;
                constrain_velocity(t);
            }
        }
        out = state_vector();
    } catch (...) {
        values_ = saved;
        epoch_ = saved_epoch;
        phase_ = saved_phase;
        throw;
    }
    values_ = saved;
    epoch_ = saved_epoch;
    phase_ = saved_phase;
    return out;
}

detail::PendingSwitch Simulation::sensitivities_before_switch(int kind, int index, double t,
                                                              const std::vector<double>& y_in) {
    detail::PendingSwitch ps;
    ps.t = t;
    ps.entries = phase_entries_;
    ps.held = sens_.held;
    const std::vector<double> saved = values_;
    const std::string saved_error = eval_error_;
    const std::vector<Coordinate> all = coordinates(*model_, program(), nullptr);
    const std::size_t n = all.size();
    const std::size_t np = sens_.parameters.size();
    const int qa = model_->attitude_index;
    std::vector<double> y = y_in;
    if (qa >= 0) {
        normalized(Quat::load(y.data() + qa)).store(y.data() + qa);
    }
    const EndCondition& cond = kind == 2 ? program().events[static_cast<std::size_t>(index)].when
                                         : program().ends[static_cast<std::size_t>(index)];
    auto perturbed = [&](const std::vector<double>& base, std::size_t j, double dx) {
        std::vector<double> yy = base;
        const Coordinate& c = all[j];
        if (c.rotation) {
            Vec3 theta{};
            at(theta, c.axis) = dx;
            (Quat::load(base.data() + c.index) * rotation_quaternion(theta))
                .store(yy.data() + c.index);
        } else {
            yy[static_cast<std::size_t>(c.index)] += dx;
        }
        return yy;
    };
    auto coordinate_step = [&](std::size_t j) {
        return all[j].rotation ? 1e-6 : step_for(y[static_cast<std::size_t>(all[j].index)]);
    };
    auto coordinate_steps = [&](std::size_t j) {
        return default_steps(all[j].rotation ? 0.0 : y[static_cast<std::size_t>(all[j].index)]);
    };
    auto with_parameter = [&](std::size_t k, double dp, const auto& body) {
        double& p = values_[static_cast<std::size_t>(sens_.parameter_slots[k])];
        const double value = p;
        p = value + dp;
        try {
            const auto result = body();
            p = value;
            return result;
        } catch (...) {
            p = value;
            throw;
        }
    };
    try {
        // The rate just before the switch: the minimal state's, with the rotation as the body's
        // rate about its own axes.
        analysis_evaluate(t, y);
        const std::vector<double> f = analysis_rates();
        const Vec3 w =
            qa >= 0 ? body_rate(Quat::load(y.data() + qa), Quat::load(f.data() + qa)) : Vec3{};
        ps.f_minus.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            ps.f_minus[i] =
                all[i].rotation ? at(w, all[i].axis) : f[static_cast<std::size_t>(all[i].index)];
        }

        // How the switching time depends on the state and the parameters.
        ps.d.assign(n, 0.0);
        ps.d_p.assign(np, 0.0);
        const std::string what = "the " + std::string(kind == 2 ? "event" : "end of the phase") +
                                 " at " + number(t) + " s (\"" + cond.condition.text() + "\")";
        if (cond.condition.is_comparison()) {
            auto g = [&](double tt, const std::vector<double>& yy) {
                analysis_evaluate(tt, yy);
                return cond.condition.value(values_);
            };
            std::vector<double> grad(n), grad_p(np), value, error;
            for (std::size_t j = 0; j < n; ++j) {
                differentiate(
                    [&](double dx) { return std::vector<double>{g(t, perturbed(y, j, dx))}; },
                    coordinate_steps(j), value, error);
                grad[j] = value[0];
            }
            for (std::size_t k = 0; k < np; ++k) {
                differentiate(
                    [&](double dp) {
                        return std::vector<double>{with_parameter(k, dp, [&] { return g(t, y); })};
                    },
                    default_steps(values_[static_cast<std::size_t>(sens_.parameter_slots[k])]),
                    value, error);
                grad_p[k] = value[0];
            }
            const double dt = 1e-6 * std::max(1.0, std::abs(t));
            const double g_t = (g(t + dt, y) - g(t - dt, y)) / (2.0 * dt);
            double g_dot = g_t, scale = std::abs(g_t);
            for (std::size_t j = 0; j < n; ++j) {
                g_dot += grad[j] * ps.f_minus[j];
                scale += std::abs(grad[j] * ps.f_minus[j]);
            }
            if (std::abs(g_dot) > 1e-9 * scale) {
                for (std::size_t j = 0; j < n; ++j) {
                    ps.d[j] = -grad[j] / g_dot;
                }
                for (std::size_t k = 0; k < np; ++k) {
                    ps.d_p[k] = -grad_p[k] / g_dot;
                }
            } else if (scale > 0.0) {
                sens_.notes.push_back(what + " was met tangentially; how its time depends on the "
                                             "state is left out");
            }
        } else {
            // Not a single comparison: locate the switch near t for a perturbed state, moving
            // along the motion (to first order) until the condition holds.
            auto holds = [&](const std::vector<double>& base, double tau) {
                std::vector<double> yy = base;
                for (std::size_t j = 0; j < n; ++j) {
                    const Coordinate& c = all[j];
                    if (!c.rotation) {
                        yy[static_cast<std::size_t>(c.index)] += tau * ps.f_minus[j];
                    }
                }
                if (qa >= 0) {
                    (Quat::load(base.data() + qa) * rotation_quaternion(tau * w))
                        .store(yy.data() + qa);
                }
                analysis_evaluate(t + tau, yy);
                return cond.condition.is_true(values_);
            };
            auto switch_time = [&](const std::vector<double>& base) -> std::optional<double> {
                double span = 1e-9 * std::max(1.0, std::abs(t));
                const double most = 1e-2 * std::max(1.0, std::abs(t));
                while (holds(base, -span) || !holds(base, span)) {
                    span *= 4.0;
                    if (span > most) {
                        return std::nullopt;
                    }
                }
                double lo = -span, hi = span;
                for (int i = 0; i < 200 && hi - lo > 4e-16 * std::max(1.0, std::abs(t)); ++i) {
                    const double mid = 0.5 * (lo + hi);
                    (holds(base, mid) ? hi : lo) = mid;
                }
                return 0.5 * (lo + hi);
            };
            bool ok = true;
            for (std::size_t j = 0; j < n && ok; ++j) {
                const double hj = coordinate_step(j);
                const auto up = switch_time(perturbed(y, j, hj));
                const auto down = switch_time(perturbed(y, j, -hj));
                ok = up && down;
                if (ok) {
                    ps.d[j] = (*up - *down) / (2.0 * hj);
                }
            }
            for (std::size_t k = 0; k < np && ok; ++k) {
                const double hk =
                    step_for(values_[static_cast<std::size_t>(sens_.parameter_slots[k])]);
                const auto up = with_parameter(k, hk, [&] { return switch_time(y); });
                const auto down = with_parameter(k, -hk, [&] { return switch_time(y); });
                ok = up && down;
                if (ok) {
                    ps.d_p[k] = (*up - *down) / (2.0 * hk);
                }
            }
            if (!ok) {
                ps.d.assign(n, 0.0);
                ps.d_p.assign(np, 0.0);
                sens_.notes.push_back(what +
                                      ": the switch could not be located for nearby "
                                      "states; how its time depends on the state is left out");
            }
        }

        // The jump of the state, as minimal coordinates around the state after the switch.
        const std::vector<double> after = jump_map(kind, index, t, y);
        auto coordinates_after = [&](const std::vector<double>& yy) {
            std::vector<double> z(n);
            for (std::size_t i = 0; i < n; ++i) {
                const Coordinate& c = all[i];
                if (c.rotation) {
                    const Vec3 r = rotation_vector(conjugate(Quat::load(after.data() + c.index)) *
                                                   normalized(Quat::load(yy.data() + c.index)));
                    z[i] = at(r, c.axis);
                } else {
                    z[i] = yy[static_cast<std::size_t>(c.index)] -
                           after[static_cast<std::size_t>(c.index)];
                }
            }
            return z;
        };
        ps.h = Matrix(n, n);
        ps.hp = Matrix(n, np);
        std::vector<double> column, error;
        for (std::size_t j = 0; j < n; ++j) {
            differentiate(
                [&](double dx) {
                    return coordinates_after(jump_map(kind, index, t, perturbed(y, j, dx)));
                },
                coordinate_steps(j), column, error);
            put_column(ps.h, j, column);
        }
        for (std::size_t k = 0; k < np; ++k) {
            differentiate(
                [&](double dp) {
                    return with_parameter(
                        k, dp, [&] { return coordinates_after(jump_map(kind, index, t, y)); });
                },
                default_steps(values_[static_cast<std::size_t>(sens_.parameter_slots[k])]), column,
                error);
            put_column(ps.hp, k, column);
        }
    } catch (const Error& e) {
        sens_.notes.push_back("the sensitivities stopped at " + number(t) +
                              " s: the model cannot be evaluated near the switch: " + e.what());
        sens_.active = false;
    }
    values_ = saved;
    eval_error_ = saved_error;
    return ps;
}

void Simulation::sensitivities_after_switch(const detail::PendingSwitch& ps) {
    if (!sens_.active || !status_.running()) {
        return;
    }
    if (phase_entries_ - ps.entries > 1) {
        sens_.notes.push_back("several phases began at " + number(ps.t) +
                              " s; the sensitivities follow the jump of the first only");
    }
    const std::size_t n = sens_.m.rows();
    const std::size_t np = sens_.parameters.size();
    // The rate just after the switch.
    const std::vector<double> saved = values_;
    const std::string saved_error = eval_error_;
    std::vector<double> f_plus(n);
    try {
        const std::vector<Coordinate> all = coordinates(*model_, program(), nullptr);
        std::vector<double> y = state_vector();
        const int qa = model_->attitude_index;
        if (qa >= 0) {
            normalized(Quat::load(y.data() + qa)).store(y.data() + qa);
        }
        analysis_evaluate(time(), y);
        const std::vector<double> f = analysis_rates();
        const Vec3 w =
            qa >= 0 ? body_rate(Quat::load(y.data() + qa), Quat::load(f.data() + qa)) : Vec3{};
        for (std::size_t i = 0; i < n; ++i) {
            f_plus[i] =
                all[i].rotation ? at(w, all[i].axis) : f[static_cast<std::size_t>(all[i].index)];
        }
    } catch (const Error& e) {
        values_ = saved;
        eval_error_ = saved_error;
        sens_.notes.push_back("the sensitivities stopped at " + number(ps.t) +
                              " s: the model cannot be evaluated after the switch: " + e.what());
        sens_.active = false;
        return;
    }
    values_ = saved;
    eval_error_ = saved_error;

    const Matrix& m = sens_.m;
    Matrix next = ps.h * m;
    std::vector<double> dt(m.cols(), 0.0);
    for (std::size_t c = 0; c < m.cols(); ++c) {
        for (std::size_t j = 0; j < n; ++j) {
            dt[c] += ps.d[j] * m(j, c);
        }
    }
    for (std::size_t k = 0; k < np; ++k) {
        if (ps.held[k] != 0) {
            for (std::size_t i = 0; i < n; ++i) {
                next(i, n + k) += ps.hp(i, k);
            }
            dt[n + k] += ps.d_p[k];
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        double jump = f_plus[i];
        for (std::size_t j = 0; j < n; ++j) {
            jump -= ps.h(i, j) * ps.f_minus[j];
        }
        for (std::size_t c = 0; c < m.cols(); ++c) {
            next(i, c) -= jump * dt[c];
        }
    }
    sens_.m = std::move(next);
    // Parameters the switch assigned no longer follow their start.
    for (std::size_t k = 0; k < np; ++k) {
        const double v = values_[static_cast<std::size_t>(sens_.parameter_slots[k])];
        if (v != sens_.parameter_values[k]) {
            sens_.held[k] = 0;
            sens_.parameter_values[k] = v;
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Results

namespace {

json rows_json(const Matrix& m) {
    json rows = json::array();
    for (std::size_t i = 0; i < m.rows(); ++i) {
        json row = json::array();
        for (std::size_t j = 0; j < m.cols(); ++j) {
            row.push_back(m(i, j));
        }
        rows.push_back(row);
    }
    return rows;
}

} // namespace

json Sensitivities::to_json() const {
    return {{"start_time", start_time},
            {"time", time},
            {"states", states},
            {"parameters", parameters},
            {"state_transition", rows_json(state_transition)},
            {"parameter_sensitivity", rows_json(parameter_sensitivity)},
            {"notes", notes}};
}

} // namespace flukt
