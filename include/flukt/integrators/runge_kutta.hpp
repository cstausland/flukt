#pragma once

#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// The right-hand side of the system dy/dt = f(t, y).
class OdeSystem {
public:
    virtual ~OdeSystem() = default;
    /// The derivatives at time t of the state y, written to dydt (as long as y).
    virtual void derivatives(double t, std::span<const double> y, std::span<double> dydt) = 0;
};

/// How a method interpolates within a step.
enum class DenseOutput : std::uint8_t {
    hermite, ///< Cubic Hermite interpolation from the values and slopes at both ends (order 3).
    dopri5,  ///< The fourth-order continuous extension of Dormand-Prince 5(4).
    dop853   ///< The seventh-order continuous extension of Dormand-Prince 8(5,3); it needs
             ///< three more evaluations, made only for steps that are interpolated.
};

/// The coefficients of an explicit Runge-Kutta method.
struct ButcherTableau {
    std::string_view name;
    std::string_view description;
    int stages = 1;
    int order = 1;         ///< Order of the solution.
    int error_order = 0;   ///< Order of the embedded error estimate; 0 for fixed-step methods.
    bool fsal = false;     ///< The last stage is evaluated at the new solution.
    std::vector<double> c; ///< Nodes, one per stage.
    std::vector<double> a; ///< stages x stages, row by row, strictly lower triangular.
    std::vector<double> b; ///< Weights of the solution.
    std::vector<double> e; ///< Weights of the error estimate; empty for fixed-step methods.
    DenseOutput dense = DenseOutput::hermite;
    /// Weights of a second, lower-order error estimate that DOP853 combines with the first:
    /// err = |e|^2 / sqrt(|e|^2 + 0.01 |e_low|^2). Empty for other methods.
    std::vector<double> e_low;

    bool adaptive() const noexcept { return !e.empty(); }
};

/// The built-in method with this name ("euler", "midpoint", "rk4", "bs32", "dopri5",
/// "dop853"), or null.
const ButcherTableau* find_method(std::string_view name) noexcept;

/// The names of all built-in methods.
std::vector<std::string> method_names();

struct IntegratorSettings {
    std::string method = "dopri5";
    double rtol = 1e-8; ///< Relative tolerance (adaptive methods).
    double atol = 1e-6; ///< Absolute tolerance (adaptive methods).
    double step = 0.0;  ///< The step size of fixed-step methods.
    double max_step = std::numeric_limits<double>::infinity();
    double initial_step = 0; ///< First step of adaptive methods; 0 chooses it automatically.
};

enum class StepStatus : std::uint8_t {
    ok,
    step_too_small, ///< The step size fell below what the time resolution allows.
    not_finite      ///< The derivatives are not finite numbers.
};

/// Everything an integrator holds between steps, as plain data: for saving a run.
struct RungeKuttaState {
    std::string method; ///< Empty for an integrator that was never set up.
    IntegratorSettings settings;
    int size = 0;
    double t = 0.0, t_previous = 0.0, h = 0.0, h_last = 0.0;
    bool has_k1 = false, has_dense = false, rejected_last = false, dense_ready = false;
    std::vector<double> y, y_previous, k, k_last, dense, atol, rtol;
    long long evaluations = 0, accepted = 0, rejected = 0;
};

/// An explicit Runge-Kutta integrator driven by a Butcher tableau, with step-size control for
/// embedded methods, dense output, and steps that land exactly on a given stop time.
///
/// It holds only plain data and can be copied; the tableau is shared.
/// The dense output of one accepted step, kept apart from the integrator that took it.
struct DenseStep {
    DenseOutput kind = DenseOutput::hermite;
    double t0 = 0.0, t1 = 0.0;
    std::vector<double> y0;           ///< The state at t0.
    std::vector<double> coefficients; ///< As the integrator keeps them for the step.

    /// The solution at time t in [t0, t1]. y must be as long as the state.
    void interpolate(double t, std::span<double> y) const noexcept;
};

class RungeKutta {
public:
    RungeKutta() = default;
    /// Throws std::invalid_argument for inconsistent settings.
    RungeKutta(const ButcherTableau& method, const IntegratorSettings& settings, int size);

    /// Sets the state, and forgets the previous step and the derivative at the current point.
    /// Throws std::invalid_argument if y is not as long as the state.
    void reset(double t, std::span<const double> y);

    /// Absolute and relative tolerances per state, replacing the scalar ones from the settings.
    void set_tolerances(std::vector<double> atol, std::vector<double> rtol);

    /// Takes one accepted step that ends no later than `t_stop`, and exactly at `t_stop` if it
    /// reaches it. Rejected trial steps are retried internally.
    StepStatus step(OdeSystem& system, double t_stop);

    double t() const noexcept { return t_; }
    std::span<const double> y() const noexcept { return y_; }
    /// The state, for small corrections after an accepted step, such as renormalising a
    /// quaternion. The dense output of the last step is not changed.
    std::span<double> mutable_y() noexcept { return y_; }
    int size() const noexcept { return n_; }

    /// Start of the last accepted step. Equal to t() before the first step and after a reset.
    double t_previous() const noexcept { return t_prev_; }
    /// The solution at time `t` within the last accepted step [t_previous(), t()]. Methods whose
    /// dense output needs more evaluations (DOP853) need prepare_interpolation() first.
    void interpolate(double t, std::span<double> y_out) const;
    /// Makes interpolate() usable for the last step. For DOP853 this evaluates the system at
    /// three points inside the step, once per step; for other methods it does nothing.
    void prepare_interpolation(OdeSystem& system);
    /// True if interpolate() can be used: there is a last step and no reset since.
    bool has_step() const noexcept { return has_dense_; }
    /// The last accepted step's dense output, prepared as for interpolate() and copied, to
    /// interpolate after later steps. Requires has_step().
    DenseStep dense_step(OdeSystem& system);

    /// The derivative at the current point, if it has been evaluated (see has_derivative()).
    std::span<const double> derivative() const noexcept {
        return {k_.data(), static_cast<std::size_t>(n_)};
    }
    bool has_derivative() const noexcept { return has_k1_; }

    /// The step size the integrator will try next.
    double next_step() const noexcept { return h_; }

    long long evaluations() const noexcept { return evaluations_; }
    long long accepted_steps() const noexcept { return accepted_; }
    long long rejected_steps() const noexcept { return rejected_; }

    const ButcherTableau& method() const noexcept { return *method_; }
    const IntegratorSettings& settings() const noexcept { return settings_; }

    /// Its state between steps, and an integrator that continues from such a state exactly.
    /// restore throws std::invalid_argument for an unknown method or sizes that do not fit.
    RungeKuttaState save() const;
    static RungeKutta restore(const RungeKuttaState& state);

private:
    double initial_step(OdeSystem& system, double t_stop);
    double error_norm(const double* y_old, const double* y_new) const;
    void prepare_dense(double h);
    double combined_error(const double* y_old, const double* y_new, double h);
    double* stage(int s) noexcept {
        return k_.data() + static_cast<std::size_t>(s) * static_cast<std::size_t>(n_);
    }

    const ButcherTableau* method_ = nullptr;
    IntegratorSettings settings_;
    int n_ = 0;
    double t_ = 0.0;
    double t_prev_ = 0.0;
    double h_ = 0.0;
    double h_last_ = 0.0;
    bool has_k1_ = false;
    bool has_dense_ = false;
    bool rejected_last_ = false;
    bool dense_ready_ = false; ///< DOP853: the extra stages of the last step are evaluated.
    std::vector<double> y_, y_prev_, y_new_, y_tmp_, err_, err_low_;
    std::vector<double> k_;      // stages x n
    std::vector<double> k_last_; // DOP853: the 16 stages of the last accepted step
    // 5 x n (dopri5), 7 x n (dop853) or 4 x n (Hermite: y0, y1, f0, f1)
    std::vector<double> dense_;
    std::vector<double> atol_, rtol_;
    long long evaluations_ = 0;
    long long accepted_ = 0;
    long long rejected_ = 0;
};

} // namespace flukt
