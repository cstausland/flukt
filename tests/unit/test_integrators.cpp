// Milestone 2: convergence, step-size control, dense output and stop times.

#include <flukt/integrators/runge_kutta.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <functional>
#include <numbers>
#include <span>
#include <vector>

using namespace flukt;

namespace {

struct Lambda : OdeSystem {
    using Function = std::function<void(double, std::span<const double>, std::span<double>)>;
    Function f;
    long long calls = 0;
    explicit Lambda(Function fn) : f(std::move(fn)) {}
    void derivatives(double t, std::span<const double> y, std::span<double> dydt) override {
        ++calls;
        f(t, y, dydt);
    }
};

// y' = -2 t y, y(0) = 1: y = exp(-t^2). Smooth and not polynomial.
Lambda gaussian() {
    return Lambda([](double t, std::span<const double> y, std::span<double> d) { d[0] = -2.0 * t * y[0]; });
}

// Harmonic oscillator: x'' = -x, x(0) = 1, v(0) = 0.
Lambda oscillator() {
    return Lambda([](double, std::span<const double> y, std::span<double> d) {
        d[0] = y[1];
        d[1] = -y[0];
    });
}

double fixed_step_error(const char* method, double h) {
    IntegratorSettings s;
    s.method = method;
    s.step = h;
    RungeKutta rk(*find_method(method), s, 1);
    Lambda sys = gaussian();
    const double y0 = 1.0;
    rk.reset(0.0, {&y0, 1});
    while (rk.t() < 1.0) {
        REQUIRE(rk.step(sys, 1.0) == StepStatus::ok);
    }
    return std::abs(rk.y()[0] - std::exp(-1.0));
}

double observed_order(const char* method, double h) {
    return std::log2(fixed_step_error(method, h) / fixed_step_error(method, h / 2));
}

} // namespace

TEST_CASE("all built-in methods are found by name") {
    for (const auto& name : method_names()) {
        const ButcherTableau* m = find_method(name);
        REQUIRE(m != nullptr);
        // Consistency: the weights sum to one, and each node equals the sum of its row.
        double bsum = 0.0;
        for (double b : m->b) {
            bsum += b;
        }
        CHECK(bsum == doctest::Approx(1.0).epsilon(1e-15));
        for (int s = 0; s < m->stages; ++s) {
            double row = 0.0;
            for (int j = 0; j < m->stages; ++j) {
                row += m->a[static_cast<std::size_t>(s * m->stages + j)];
            }
            // DOP853's coefficients reach 150 and cancel, so its rows sum to about 1e-14.
            CHECK(row == doctest::Approx(m->c[static_cast<std::size_t>(s)]).epsilon(1e-13));
        }
        double esum = 0.0;
        for (double e : m->e) {
            esum += e;
        }
        CHECK(std::abs(esum) < 1e-15);
    }
    CHECK(find_method("rk45") == nullptr);
}

TEST_CASE("fixed-step methods converge with their order") {
    CHECK(observed_order("euler", 0.01) == doctest::Approx(1.0).epsilon(0.05));
    CHECK(observed_order("midpoint", 0.01) == doctest::Approx(2.0).epsilon(0.05));
    CHECK(observed_order("rk4", 0.05) == doctest::Approx(4.0).epsilon(0.05));
}

TEST_CASE("adaptive methods meet their tolerance on a long oscillator run") {
    for (const char* method : {"bs32", "dopri5", "dop853"}) {
        CAPTURE(method);
        for (double tol : {1e-6, 1e-9}) {
            CAPTURE(tol);
            IntegratorSettings s;
            s.method = method;
            s.rtol = tol;
            s.atol = tol;
            RungeKutta rk(*find_method(method), s, 2);
            Lambda sys = oscillator();
            const double y0[2] = {1.0, 0.0};
            rk.reset(0.0, y0);
            const double t_end = 10 * 2 * std::numbers::pi;
            while (rk.t() < t_end) {
                REQUIRE(rk.step(sys, t_end) == StepStatus::ok);
            }
            CHECK(rk.t() == t_end); // lands exactly
            const double error = std::hypot(rk.y()[0] - 1.0, rk.y()[1]);
            // Global error grows over many steps; allow a generous factor over the tolerance.
            CHECK(error < 300 * tol);
        }
    }
}

TEST_CASE("dopri5 uses six derivative evaluations per accepted step") {
    IntegratorSettings s;
    RungeKutta rk(*find_method("dopri5"), s, 2);
    Lambda sys = oscillator();
    const double y0[2] = {1.0, 0.0};
    rk.reset(0.0, y0);
    while (rk.t() < 50.0) {
        REQUIRE(rk.step(sys, 50.0) == StepStatus::ok);
    }
    // One for the first derivative, one for the initial step size, six per attempted step.
    const long long attempts = rk.accepted_steps() + rk.rejected_steps();
    CHECK(rk.evaluations() == 2 + 6 * attempts);
    CHECK(sys.calls == rk.evaluations());
}

TEST_CASE("dop853 uses twelve evaluations per step, and three more for interpolation") {
    IntegratorSettings s;
    s.rtol = 1e-12;
    s.atol = 1e-12;
    RungeKutta rk(*find_method("dop853"), s, 2);
    Lambda sys = oscillator();
    const double y0[2] = {1.0, 0.0};
    rk.reset(0.0, y0);
    long long interpolated = 0;
    while (rk.t() < 50.0) {
        REQUIRE(rk.step(sys, 50.0) == StepStatus::ok);
        if (rk.accepted_steps() % 3 == 0) {
            double y[2];
            rk.prepare_interpolation(sys);
            rk.prepare_interpolation(sys); // only once per step
            rk.interpolate(rk.t_previous() + 0.5 * (rk.t() - rk.t_previous()), y);
            ++interpolated;
        }
    }
    const long long attempts = rk.accepted_steps() + rk.rejected_steps();
    CHECK(rk.evaluations() == 2 + 12 * attempts + 3 * interpolated);
    CHECK(sys.calls == rk.evaluations());
    // Without preparation, interpolation is refused rather than wrong.
    REQUIRE(rk.step(sys, 60.0) == StepStatus::ok);
    double y[2];
    CHECK_THROWS((void)rk.interpolate(rk.t() - 0.1, y));
}

TEST_CASE("dop853 is eighth order, with a seventh-order dense output") {
    auto run = [](double h, double& interpolation) {
        IntegratorSettings s;
        s.initial_step = h;
        s.max_step = h;
        s.rtol = 1.0; // accept every step: this measures the method itself
        s.atol = 1.0;
        RungeKutta rk(*find_method("dop853"), s, 1);
        Lambda sys = gaussian();
        const double y0 = 1.0;
        rk.reset(0.0, {&y0, 1});
        interpolation = 0.0;
        while (rk.t() < 1.0) {
            REQUIRE(rk.step(sys, 1.0) == StepStatus::ok);
            rk.prepare_interpolation(sys);
            for (double theta : {0.3, 0.6}) {
                const double t = rk.t_previous() + theta * (rk.t() - rk.t_previous());
                double y;
                rk.interpolate(t, {&y, 1});
                interpolation = std::max(interpolation, std::abs(y - std::exp(-t * t)));
            }
        }
        return std::abs(rk.y()[0] - std::exp(-1.0));
    };
    double i1 = 0.0, i2 = 0.0;
    const double e1 = run(0.25, i1);
    const double e2 = run(0.125, i2);
    MESSAGE("dop853 orders: solution " << std::log2(e1 / e2) << ", dense output "
                                        << std::log2(i1 / i2));
    CHECK(std::log2(e1 / e2) > 7.5);
    CHECK(std::log2(i1 / i2) > 6.5);
}

TEST_CASE("dense output: dopri5 is fourth order, Hermite third order, within one step") {
    auto interpolation_error = [](const char* method, double h) {
        IntegratorSettings s;
        s.method = method;
        s.step = h;
        s.initial_step = h;
        s.rtol = 1.0; // accept any step: this measures the interpolant only
        s.atol = 1.0;
        RungeKutta rk(*find_method(method), s, 1);
        Lambda sys = gaussian();
        const double t0 = 0.3;
        const double y0 = std::exp(-t0 * t0);
        rk.reset(t0, {&y0, 1});
        REQUIRE(rk.step(sys, t0 + h) == StepStatus::ok);
        double worst = 0.0;
        for (double theta : {0.2, 0.5, 0.7}) {
            const double t = t0 + theta * h;
            double y;
            rk.interpolate(t, {&y, 1});
            worst = std::max(worst, std::abs(y - std::exp(-t * t)));
        }
        return worst;
    };
    // Local error of an order-p interpolant is O(h^(p+1)).
    const double dopri =
        std::log2(interpolation_error("dopri5", 0.2) / interpolation_error("dopri5", 0.1));
    CHECK(dopri > 4.6);
    const double hermite =
        std::log2(interpolation_error("rk4", 0.05) / interpolation_error("rk4", 0.025));
    CHECK(hermite > 3.7);
}

TEST_CASE("dense output matches the solution between steps of an adaptive run") {
    IntegratorSettings s;
    s.rtol = 1e-10;
    s.atol = 1e-10;
    RungeKutta rk(*find_method("dopri5"), s, 2);
    Lambda sys = oscillator();
    const double y0[2] = {1.0, 0.0};
    rk.reset(0.0, y0);
    double worst = 0.0;
    while (rk.t() < 20.0) {
        REQUIRE(rk.step(sys, 20.0) == StepStatus::ok);
        for (double theta : {0.1, 0.5, 0.9}) {
            const double t = rk.t_previous() + theta * (rk.t() - rk.t_previous());
            double y[2];
            rk.interpolate(t, y);
            worst = std::max(worst, std::abs(y[0] - std::cos(t)));
        }
    }
    CHECK(worst < 1e-8);
}

TEST_CASE("steps land exactly on stop times without slivers") {
    IntegratorSettings s;
    s.rtol = 1e-6;
    RungeKutta rk(*find_method("dopri5"), s, 2);
    Lambda sys = oscillator();
    const double y0[2] = {1.0, 0.0};
    rk.reset(0.0, y0);
    for (double stop : {0.1, 0.1000001, 0.73, 1.0, 5.0}) {
        while (rk.t() < stop) {
            REQUIRE(rk.step(sys, stop) == StepStatus::ok);
            CHECK(rk.t() <= stop);
        }
        CHECK(rk.t() == stop);
    }
    // Reaching a stop time again does nothing.
    const long long before = rk.accepted_steps();
    REQUIRE(rk.step(sys, 5.0) == StepStatus::ok);
    CHECK(rk.accepted_steps() == before);
}

TEST_CASE("fixed-step methods shorten the last step to land on the stop time") {
    IntegratorSettings s;
    s.method = "rk4";
    s.step = 0.3;
    RungeKutta rk(*find_method("rk4"), s, 1);
    Lambda sys = gaussian();
    const double y0 = 1.0;
    rk.reset(0.0, {&y0, 1});
    int steps = 0;
    while (rk.t() < 1.0) {
        REQUIRE(rk.step(sys, 1.0) == StepStatus::ok);
        ++steps;
    }
    CHECK(steps == 4); // 0.3, 0.6, 0.9, 1.0
    CHECK(rk.t() == 1.0);
}

TEST_CASE("reset forgets the step and the derivative") {
    IntegratorSettings s;
    RungeKutta rk(*find_method("dopri5"), s, 2);
    Lambda sys = oscillator();
    const double y0[2] = {1.0, 0.0};
    rk.reset(0.0, y0);
    REQUIRE(rk.step(sys, 1.0) == StepStatus::ok);
    CHECK(rk.has_step());
    CHECK(rk.has_derivative());
    const double y1[2] = {0.0, 1.0};
    rk.reset(2.0, y1);
    CHECK_FALSE(rk.has_step());
    CHECK_FALSE(rk.has_derivative());
    CHECK(rk.t() == 2.0);
    CHECK(rk.t_previous() == 2.0);
}

TEST_CASE("a solution that blows up stops with a clear status") {
    // y' = y^2, y(0) = 1: y = 1 / (1 - t) blows up at t = 1.
    IntegratorSettings s;
    RungeKutta rk(*find_method("dopri5"), s, 1);
    Lambda sys([](double, std::span<const double> y, std::span<double> d) { d[0] = y[0] * y[0]; });
    const double y0 = 1.0;
    rk.reset(0.0, {&y0, 1});
    StepStatus status = StepStatus::ok;
    for (int i = 0; i < 100000 && status == StepStatus::ok && rk.t() < 2.0; ++i) {
        status = rk.step(sys, 2.0);
    }
    // The integrator gets as close to the singularity as rounding allows, then gives up.
    CHECK(status != StepStatus::ok);
    CHECK(std::abs(rk.t() - 1.0) < 1e-3);
}

TEST_CASE("non-finite derivatives are reported") {
    IntegratorSettings s;
    RungeKutta rk(*find_method("dopri5"), s, 1);
    Lambda sys([](double, std::span<const double>, std::span<double> d) { d[0] = std::nan(""); });
    const double y0 = 1.0;
    rk.reset(0.0, {&y0, 1});
    CHECK(rk.step(sys, 1.0) == StepStatus::not_finite);
}

TEST_CASE("invalid settings are rejected") {
    IntegratorSettings s;
    s.method = "rk4";
    CHECK_THROWS((void)RungeKutta(*find_method("rk4"), s, 1)); // no step size
    IntegratorSettings t;
    t.rtol = 0;
    t.atol = 0;
    CHECK_THROWS((void)RungeKutta(*find_method("dopri5"), t, 1));
}
