// Linearization of the motion at the current point (docs/analysis.md).
//
// The state is taken in its minimal form: the attitude quaternion becomes three small rotations
// of the body about its own axes, measured from the attitude at the point as it turns with the
// body's own rotation there (an error state). The matrices come from central differences with
// two perturbation sizes, combined by Richardson's extrapolation, whose difference estimates
// the error. The run itself is left as it was.

#include "analysis_internal.hpp"

#include <flukt/core/error.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/sim/analysis.hpp>
#include <flukt/sim/simulation.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace flukt {

namespace {

using namespace analysis;

} // namespace

LinearModel Simulation::linearize(const LinearizeOptions& options) {
    ensure_initialized();
    if (!status_.running()) {
        throw Error("linearize: the run has ended; linearize before it ends");
    }
    const PhaseProgram& p = program();
    const double t0 = time();
    const std::vector<double> y_saved = state_vector();
    const std::string error_saved = eval_error_;
    const int qa = model_->attitude_index;

    // Every coordinate of the minimal state, and those integrated in this phase.
    std::vector<std::size_t> integrated;
    const std::vector<Coordinate> all = coordinates(*model_, p, &integrated);
    auto coordinate_index = [&](const std::string& name) -> int {
        for (std::size_t i = 0; i < all.size(); ++i) {
            if (all[i].name == name) {
                return static_cast<int>(i);
            }
        }
        return -1;
    };
    // Names to components: vectors expand, and so does "state.rotation".
    auto expand = [&](const std::vector<std::string>& names, const char* what) {
        std::vector<std::string> out;
        for (const std::string& n : names) {
            if (n == "state.rotation") {
                out.insert(out.end(), rotation_names.begin(), rotation_names.end());
            } else if (n == "state.attitude" || n.starts_with("state.attitude.")) {
                throw Error(std::string("linearize: ") + what +
                            ": the attitude enters as three small rotations, state.rotation.x, "
                            ".y and .z, not as the quaternion's components");
            } else if (coordinate_index(n) >= 0) {
                out.push_back(n);
            } else {
                try {
                    for (const std::string& c : model_->column_names({n})) {
                        out.push_back(c);
                    }
                } catch (const Error& e) {
                    throw Error(std::string("linearize: ") + what + ": " + e.what());
                }
            }
        }
        return out;
    };

    LinearModel lm;
    lm.time = t0;
    lm.phase = p.name;
    lm.inputs = expand(options.inputs, "inputs");
    lm.outputs = expand(options.outputs, "outputs");
    const std::vector<std::string> wanted = expand(options.states, "states");

    // The coordinates perturbed: the integrated ones, or the ones named. Named variables that
    // are not state coordinates make the model in those coordinates instead.
    std::vector<std::size_t> perturbed = integrated;
    std::vector<std::string> transform; // coordinates to transform to, if any
    if (!wanted.empty()) {
        const bool selection = std::all_of(wanted.begin(), wanted.end(), [&](const std::string& n) {
            return coordinate_index(n) >= 0;
        });
        if (selection) {
            perturbed.clear();
            for (const std::string& n : wanted) {
                const auto i = static_cast<std::size_t>(coordinate_index(n));
                if (std::find(perturbed.begin(), perturbed.end(), i) != perturbed.end()) {
                    throw Error("linearize: states: '" + n + "' is named twice");
                }
                perturbed.push_back(i);
            }
        } else {
            if (wanted.size() != integrated.size()) {
                std::string names;
                for (std::size_t i : integrated) {
                    names += (names.empty() ? "" : ", ") + all[i].name;
                }
                throw Error("linearize: states: " + std::to_string(wanted.size()) +
                            " coordinates for " + std::to_string(integrated.size()) +
                            " states. Coordinates other than the states themselves must "
                            "determine all the states integrated in phase '" +
                            p.name + "': " + names);
            }
            transform = wanted;
        }
    }
    if (perturbed.empty()) {
        throw Error("linearize: phase '" + p.name + "' integrates no states");
    }

    // Slots of the inputs, the outputs and the coordinates to transform to; -1 for a state
    // coordinate, read from the coordinates instead.
    auto slot_of = [&](const std::string& name, const char* what, bool stored) -> int {
        if (coordinate_index(name) >= 0 && !stored) {
            const Coordinate& c = all[static_cast<std::size_t>(coordinate_index(name))];
            if (c.rotation) {
                return -1;
            }
        }
        const VarRef r = var(name);
        if (stored) {
            const VariableInfo& info = model_->vars[r.variable];
            if (info.origin != Origin::stored || r.offset == model_->time_slot ||
                r.offset == model_->phase_time_slot) {
                throw Error("linearize: " + std::string(what) + ": '" + name + "' is " +
                            std::string(to_string(info.origin)) +
                            "; inputs must be stored variables ({\"initial\": ...})");
            }
        } else {
            check_available(r, name);
        }
        return r.offset;
    };
    std::vector<int> input_slots, output_slots, transform_slots;
    for (const std::string& n : lm.inputs) {
        input_slots.push_back(slot_of(n, "inputs", true));
    }
    for (const std::string& n : lm.outputs) {
        output_slots.push_back(slot_of(n, "outputs", false));
    }
    for (const std::string& n : transform) {
        transform_slots.push_back(slot_of(n, "states", false));
    }

    // Perturbation sizes: the one given, or a small and a large one (default_steps).
    auto steps_for = [&](const std::string& name, double value) {
        for (const auto& [key, h] : options.steps) {
            if (name == key || name.starts_with(key + ".")) {
                if (!(h > 0.0) || !std::isfinite(h)) {
                    throw Error("linearize: steps: '" + key + "' must be a positive number");
                }
                return std::vector<double>{h};
            }
        }
        return default_steps(value);
    };
    for (const auto& step : options.steps) {
        const std::string& key = step.first; // a lambda below uses it (no structured binding)
        const bool known =
            std::any_of(all.begin(), all.end(),
                        [&](const Coordinate& c) {
                            return c.name == key || c.name.starts_with(key + ".");
                        }) ||
            std::any_of(lm.inputs.begin(), lm.inputs.end(), [&](const std::string& n) {
                return n == key || n.starts_with(key + ".");
            });
        if (!known) {
            throw Error("linearize: steps: '" + key +
                        "' is neither a state coordinate nor an input");
        }
    }

    // The point, with a unit quaternion, and the body's rotation there relative to the
    // integration frame (body axes).
    struct Point {
        double t = 0.0;
        std::vector<double> y;
        Vec3 omega; ///< The reference attitude's own rotation.
    };
    auto rates_here = [&]() {
        // The rates of the state, read like derivatives() does, after an evaluation.
        std::vector<double> f(static_cast<std::size_t>(model_->state_size), 0.0);
        std::size_t k = 0;
        for (std::size_t i = 0; i < model_->states.size(); ++i) {
            const int rate = p.rate_offsets[i];
            for (int j = 0; j < model_->states[i].size; ++j) {
                f[k++] = rate >= 0 ? values_[static_cast<std::size_t>(rate + j)] : 0.0;
            }
        }
        return f;
    };
    // Evaluates there; a problem is an error of the linearization, not of the run.
    auto evaluate_point = [&](double t, const std::vector<double>& y) {
        evaluate_full(t, y);
        evaluate_extras();
        std::string why;
        if (lua_ && lua_->failed()) {
            why = lua_->error();
        } else if (eval_error_ != error_saved) {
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
            eval_error_ = error_saved;
            evaluate_full(t0, y_saved);
            evaluate_extras();
            throw Error("linearize: the model cannot be evaluated near the point: " + why);
        }
    };
    auto body_rate = [&](const std::vector<double>& y, const std::vector<double>& f) {
        if (qa < 0) {
            return Vec3{};
        }
        const Quat q = Quat::load(y.data() + qa);
        const Quat qdot = Quat::load(f.data() + qa);
        return 2.0 * (conjugate(q) * qdot).vector_part();
    };
    auto make_point = [&](double t, std::vector<double> y) {
        if (qa >= 0) {
            normalized(Quat::load(y.data() + qa)).store(y.data() + qa);
        }
        evaluate_point(t, y);
        Point pt{t, y, {}};
        pt.omega = body_rate(y, rates_here());
        return pt;
    };

    // What one evaluation gives: the rates of the perturbed coordinates (rotations as the rates
    // of the error rotation), the outputs, and the coordinates to transform to.
    struct Values {
        std::vector<double> rates, outputs, coordinates;
    };
    // Evaluates at the point with coordinate `which` (an index into `all`, or -1) moved by
    // dx, and input `input` (or -1) moved by du.
    auto evaluate = [&](const Point& pt, int which, double dx, int input, double du) {
        std::vector<double> y = pt.y;
        Vec3 theta{};
        if (which >= 0) {
            const Coordinate& c = all[static_cast<std::size_t>(which)];
            if (c.rotation) {
                at(theta, c.axis) = dx;
                const Quat q = Quat::load(pt.y.data() + c.index) * rotation_quaternion(theta);
                q.store(y.data() + c.index);
            } else {
                y[static_cast<std::size_t>(c.index)] += dx;
            }
        }
        double saved_input = 0.0;
        if (input >= 0) {
            double& u =
                values_[static_cast<std::size_t>(input_slots[static_cast<std::size_t>(input)])];
            saved_input = u;
            u += du;
        }
        try {
            evaluate_point(pt.t, y);
        } catch (...) {
            if (input >= 0) {
                values_[static_cast<std::size_t>(input_slots[static_cast<std::size_t>(input)])] =
                    saved_input;
            }
            throw;
        }
        const std::vector<double> f = rates_here();
        Values out;
        // The error rotation's rate, for the rotation coordinates.
        Vec3 theta_rate{};
        if (qa >= 0) {
            const Vec3 w = body_rate(y, f);
            const Vec3 w0 = rotate(conjugate(rotation_quaternion(theta)), pt.omega);
            theta_rate = jr_inverse_times(theta, w - w0);
        }
        for (std::size_t i : perturbed) {
            const Coordinate& c = all[i];
            out.rates.push_back(c.rotation ? at(theta_rate, c.axis)
                                           : f[static_cast<std::size_t>(c.index)]);
        }
        auto read = [&](const std::string& name, int slot) {
            if (slot >= 0) {
                return values_[static_cast<std::size_t>(slot)];
            }
            const Coordinate& c = all[static_cast<std::size_t>(coordinate_index(name))];
            return at(theta, c.axis);
        };
        for (std::size_t i = 0; i < output_slots.size(); ++i) {
            out.outputs.push_back(read(lm.outputs[i], output_slots[i]));
        }
        for (std::size_t i = 0; i < transform_slots.size(); ++i) {
            out.coordinates.push_back(read(transform[i], transform_slots[i]));
        }
        if (input >= 0) {
            values_[static_cast<std::size_t>(input_slots[static_cast<std::size_t>(input)])] =
                saved_input;
        }
        return out;
    };

    const std::size_t n = perturbed.size();
    const std::size_t m = lm.inputs.size();
    const std::size_t r = lm.outputs.size();
    Matrix a(n, n), a_err(n, n), b(n, m), b_err(n, m), c(r, n), c_err(r, n), d(r, m), d_err(r, m);
    Matrix t_mat(transform.size(), n), t_err(transform.size(), n);
    Matrix s_mat(transform.size(), m), s_err(transform.size(), m);

    // One column of each matrix: the derivatives of the rates, the outputs and the
    // coordinates, from evaluations `at(delta)`, written to column `j` of the matrices given.
    auto columns = [&](const auto& at, const std::vector<double>& steps, std::size_t j, Matrix* rm,
                       Matrix* re, Matrix* om, Matrix* oe, Matrix* zm, Matrix* ze) {
        std::vector<double> value, error;
        differentiate(
            [&](double delta) {
                const Values v = at(delta);
                std::vector<double> flat = v.rates;
                flat.insert(flat.end(), v.outputs.begin(), v.outputs.end());
                flat.insert(flat.end(), v.coordinates.begin(), v.coordinates.end());
                return flat;
            },
            steps, value, error);
        std::size_t k = 0;
        const std::size_t counts[3] = {n, r, transform.size()};
        Matrix* values[3] = {rm, om, zm};
        Matrix* errors[3] = {re, oe, ze};
        for (int part = 0; part < 3; ++part) {
            for (std::size_t i = 0; i < counts[part]; ++i, ++k) {
                if (values[part] != nullptr) {
                    (*values[part])(i, j) = value[k];
                    (*errors[part])(i, j) = error[k];
                }
            }
        }
    };
    // Columns for the state coordinates, at a point.
    auto state_columns = [&](const Point& pt, Matrix* am, Matrix* ae, Matrix* cm, Matrix* ce,
                             Matrix& tm, Matrix& te) {
        for (std::size_t j = 0; j < n; ++j) {
            const Coordinate& co = all[perturbed[j]];
            const double value = co.rotation ? 0.0 : pt.y[static_cast<std::size_t>(co.index)];
            const int which = static_cast<int>(perturbed[j]);
            columns([&](double dx) { return evaluate(pt, which, dx, -1, 0.0); },
                    steps_for(co.name, value), j, am, ae, cm, ce, &tm, &te);
        }
    };

    try {
        const Point base = make_point(t0, y_saved);
        state_columns(base, &a, &a_err, &c, &c_err, t_mat, t_err);
        for (std::size_t k = 0; k < m; ++k) {
            const double value = values_[static_cast<std::size_t>(input_slots[k])];
            const int input = static_cast<int>(k);
            columns([&](double du) { return evaluate(base, -1, 0.0, input, du); },
                    steps_for(lm.inputs[k], value), k, &b, &b_err, &d, &d_err, &s_mat, &s_err);
        }

        if (!transform.empty()) {
            // The coordinates z(x, t): dz = T dx, so dz/dt = (T A + dT/dt) T^-1 dz + T B du,
            // with dT/dt the rate of T along the motion, from T a little before and after.
            for (std::size_t i = 0; i < transform.size(); ++i) {
                for (std::size_t k = 0; k < m; ++k) {
                    const double scale =
                        std::max(1.0, std::abs(values_[static_cast<std::size_t>(input_slots[k])]));
                    double row = 0.0;
                    for (std::size_t j = 0; j < n; ++j) {
                        row = std::max(row, std::abs(t_mat(i, j)));
                    }
                    if (std::abs(s_mat(i, k)) * scale >
                        1e-9 * std::max(1.0, row) + 10.0 * s_err(i, k)) {
                        throw Error("linearize: states: the coordinate '" + transform[i] +
                                    "' changes with the input '" + lm.inputs[k] +
                                    "'; coordinates must depend on the state only");
                    }
                }
            }
            // T^-1, from T with its rows and columns scaled to a largest element of 1, so that
            // a pivot near zero within the differences' accuracy shows that the coordinates
            // leave some combination of states undetermined.
            const std::string phase_states = "' in phase '" + p.name + "'";
            std::vector<double> row_scale(n, 0.0), column_scale(n, 0.0);
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = 0; j < n; ++j) {
                    row_scale[i] = std::max(row_scale[i], std::abs(t_mat(i, j)));
                }
                if (row_scale[i] == 0.0) {
                    throw Error("linearize: states: the coordinate '" + transform[i] +
                                "' does not change with any state integrated in phase '" + p.name +
                                "'");
                }
            }
            for (std::size_t j = 0; j < n; ++j) {
                for (std::size_t i = 0; i < n; ++i) {
                    column_scale[j] =
                        std::max(column_scale[j], std::abs(t_mat(i, j)) / row_scale[i]);
                }
                if (column_scale[j] == 0.0) {
                    throw Error("linearize: states: no coordinate changes with the state '" +
                                all[perturbed[j]].name + phase_states);
                }
            }
            Matrix scaled(n, n);
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = 0; j < n; ++j) {
                    scaled(i, j) = t_mat(i, j) / row_scale[i] / column_scale[j];
                }
            }
            std::size_t bad = 0;
            Matrix t_inv;
            try {
                t_inv = solve(scaled, Matrix::identity(n), &bad, 1e-8);
            } catch (const Error&) {
                throw Error("linearize: states: the coordinates do not determine the state: they "
                            "leave '" +
                            all[perturbed[bad]].name +
                            "' (or a combination of it with the states before it) undetermined");
            }
            for (std::size_t i = 0; i < n; ++i) {
                for (std::size_t j = 0; j < n; ++j) {
                    t_inv(i, j) /= column_scale[i] * row_scale[j];
                }
            }
            const std::vector<double> f0 = [&] {
                evaluate_point(t0, base.y);
                return rates_here();
            }();
            const double tau = 1e-3 / std::max(1.0, norm(base.omega));
            auto moved = [&](double dt) {
                std::vector<double> y = base.y;
                for (std::size_t k = 0; k < y.size(); ++k) {
                    y[k] += dt * f0[k];
                }
                if (qa >= 0) {
                    const Quat q =
                        Quat::load(base.y.data() + qa) * rotation_quaternion(dt * base.omega);
                    q.store(y.data() + qa);
                }
                return make_point(t0 + dt, y);
            };
            Matrix t_plus(transform.size(), n), t_minus(transform.size(), n),
                scratch(transform.size(), n);
            state_columns(moved(tau), nullptr, nullptr, nullptr, nullptr, t_plus, scratch);
            state_columns(moved(-tau), nullptr, nullptr, nullptr, nullptr, t_minus, scratch);
            const Matrix t_rate = (1.0 / (2.0 * tau)) * (t_plus - t_minus);

            const Matrix a_z = (t_mat * a + t_rate) * t_inv;
            const Matrix inv_abs = abs(t_inv);
            a_err = abs(t_mat) * a_err * inv_abs;
            b_err = abs(t_mat) * b_err;
            c_err = c_err * inv_abs;
            a = a_z;
            b = t_mat * b;
            c = c * t_inv;
            lm.states = transform;
        } else {
            for (std::size_t i : perturbed) {
                lm.states.push_back(all[i].name);
            }
        }
    } catch (...) {
        eval_error_ = error_saved;
        evaluate_full(t0, y_saved);
        evaluate_extras();
        throw;
    }
    // Leave the run as it was.
    eval_error_ = error_saved;
    evaluate_full(t0, y_saved);
    evaluate_extras();

    lm.a = std::move(a);
    lm.b = std::move(b);
    lm.c = std::move(c);
    lm.d = std::move(d);
    lm.a_error = std::move(a_err);
    lm.b_error = std::move(b_err);
    lm.c_error = std::move(c_err);
    lm.d_error = std::move(d_err);
    lm.eigenvalues = eigenvalues(lm.a);
    return lm;
}

// ---------------------------------------------------------------------------------------------
// Results

namespace {

json matrix_json(const Matrix& m) {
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

LinearizeOptions linearize_options(const json& options) {
    if (options.is_null()) {
        return {};
    }
    if (!options.is_object()) {
        throw Error("linearize: the options must be an object: {\"inputs\", \"outputs\", "
                    "\"states\", \"steps\"}");
    }
    LinearizeOptions o;
    auto names = [&](const char* key, std::vector<std::string>& out) {
        if (!options.contains(key)) {
            return;
        }
        const json& v = options.at(key);
        if (!v.is_array() ||
            !std::all_of(v.begin(), v.end(), [](const json& x) { return x.is_string(); })) {
            throw Error(std::string("linearize: \"") + key + "\" must be a list of names");
        }
        out = v.get<std::vector<std::string>>();
    };
    for (const auto& item : options.items()) {
        if (item.key() != "inputs" && item.key() != "outputs" && item.key() != "states" &&
            item.key() != "steps") {
            throw Error("linearize: unknown option '" + item.key() +
                        "'; the options are inputs, outputs, states and steps");
        }
    }
    names("inputs", o.inputs);
    names("outputs", o.outputs);
    names("states", o.states);
    if (options.contains("steps")) {
        const json& s = options.at("steps");
        if (!s.is_object()) {
            throw Error("linearize: \"steps\" must be an object of names and sizes");
        }
        for (const auto& item : s.items()) {
            if (!item.value().is_number()) {
                throw Error("linearize: steps: '" + item.key() + "' must be a number");
            }
            o.steps[item.key()] = item.value().get<double>();
        }
    }
    return o;
}

json LinearModel::to_json() const {
    json e = json::array();
    for (const auto& v : eigenvalues) {
        e.push_back({v.real(), v.imag()});
    }
    return {{"time", time},
            {"phase", phase},
            {"states", states},
            {"inputs", inputs},
            {"outputs", outputs},
            {"A", matrix_json(a)},
            {"B", matrix_json(b)},
            {"C", matrix_json(c)},
            {"D", matrix_json(d)},
            {"errors",
             {{"A", matrix_json(a_error)},
              {"B", matrix_json(b_error)},
              {"C", matrix_json(c_error)},
              {"D", matrix_json(d_error)}}},
            {"eigenvalues", e},
            {"modes", describe_modes(eigenvalues)}};
}

json describe_modes(const std::vector<std::complex<double>>& eigenvalues) {
    std::vector<std::complex<double>> values;
    for (const auto& v : eigenvalues) {
        if (v.imag() >= 0.0) {
            values.push_back(v);
        }
    }
    std::sort(values.begin(), values.end(),
              [](const auto& x, const auto& y) { return std::abs(x) < std::abs(y); });
    json out = json::array();
    for (const auto& v : values) {
        json mode = {{"eigenvalue", {v.real(), v.imag()}}};
        const double size = std::abs(v);
        if (v.imag() > 0.0) {
            mode["kind"] = "oscillation";
            mode["natural_frequency"] = size;
            mode["damping_ratio"] = -v.real() / size;
            mode["period"] = 2.0 * std::numbers::pi / v.imag();
        } else if (v.real() < 0.0) {
            mode["kind"] = "decay";
            mode["time_constant"] = -1.0 / v.real();
        } else if (v.real() > 0.0) {
            mode["kind"] = "growth";
            mode["time_to_double"] = std::numbers::ln2 / v.real();
        } else {
            mode["kind"] = "neutral";
        }
        out.push_back(mode);
    }
    return out;
}

} // namespace flukt
