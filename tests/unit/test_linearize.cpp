// Milestone 21, part 1: linearization. Against exact linear models (two-body motion, a spinning
// rigid body), against the nonlinear motion of the F-16 for small inputs, and in other
// coordinates.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <string>
#include <vector>

using namespace flukt;

namespace {

bool contains(const std::vector<std::complex<double>>& values, std::complex<double> v,
              double tolerance) {
    return std::any_of(values.begin(), values.end(),
                       [&](const auto& x) { return std::abs(x - v) <= tolerance; });
}

std::size_t index_of(const std::vector<std::string>& names, const std::string& name) {
    const auto it = std::find(names.begin(), names.end(), name);
    REQUIRE(it != names.end());
    return static_cast<std::size_t>(it - names.begin());
}

/// The response of a linear model to a step du in its first input, from zero, at the times
/// given, by the classical Runge-Kutta method with small steps.
std::vector<std::vector<double>> linear_response(const LinearModel& lm, double du,
                                                 const std::vector<double>& times) {
    const std::size_t n = lm.a.rows();
    std::vector<double> x(n, 0.0);
    auto f = [&](const std::vector<double>& s) {
        std::vector<double> d(n, 0.0);
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                d[i] += lm.a(i, j) * s[j];
            }
            d[i] += lm.b(i, 0) * du;
        }
        return d;
    };
    std::vector<std::vector<double>> out;
    double t = 0.0;
    const double dt = 1e-3;
    for (double target : times) {
        while (t < target - 1e-12) {
            const double h = std::min(dt, target - t);
            const auto k1 = f(x);
            std::vector<double> s(n);
            for (std::size_t i = 0; i < n; ++i) {
                s[i] = x[i] + 0.5 * h * k1[i];
            }
            const auto k2 = f(s);
            for (std::size_t i = 0; i < n; ++i) {
                s[i] = x[i] + 0.5 * h * k2[i];
            }
            const auto k3 = f(s);
            for (std::size_t i = 0; i < n; ++i) {
                s[i] = x[i] + h * k3[i];
            }
            const auto k4 = f(s);
            for (std::size_t i = 0; i < n; ++i) {
                x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            }
            t += h;
        }
        std::vector<double> y(lm.c.rows(), 0.0);
        for (std::size_t i = 0; i < y.size(); ++i) {
            for (std::size_t j = 0; j < n; ++j) {
                y[i] += lm.c(i, j) * x[j];
            }
            y[i] += lm.d(i, 0) * du;
        }
        out.push_back(y);
    }
    return out;
}

/// The F-16 of the example, trimmed for level flight, with the pilot's stick as a stored input.
std::shared_ptr<const Model> f16() {
    json c = parse_json(
        DiskFileProvider().read(std::string(FLUKT_SOURCE_DIR) + "/examples/f16.jsonc", ""),
        "f16.jsonc");
    c["vehicle"]["inputs"]["f16_control.longStk"] = {{"initial", 0.0}};
    c["setup"]["record"] = json::object();
    return build_model(c, std::string(FLUKT_SOURCE_DIR) + "/examples");
}

} // namespace

TEST_CASE("linearizing two-body motion gives the gravity gradient") {
    const json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial"},
      "setup": {"motion": "3dof", "vehicle": {"mass": 100},
                "variables": {"thrust": {"initial": 0}},
                "models": {"gravity": {"type": "point_mass"},
                           "push": {"type": "force", "frame": "integration", "components": ["thrust", 0, 0]}},
                "initial_state": {"position": {"cartesian": [7000000, 1000000, 500000]},
                                  "velocity": {"cartesian": [-500, 7400, 1000]}},
                "stop": "time >= 100"}})");
    Simulation sim(build_model(c));
    const std::vector<double> before = sim.state();
    LinearizeOptions o;
    o.inputs = {"thrust"};
    o.outputs = {"motion.specific_force.x", "state.position.y"};
    const LinearModel lm = sim.linearize(o);
    REQUIRE(lm.states.size() == 6);
    CHECK(lm.states[0] == "state.position.x");
    CHECK(lm.states[5] == "state.velocity.z");

    // dr/dt = v; dv/dt = mu / r^3 (3 r r^T / r^2 - I) r.
    const double mu = 3.986004418e14;
    const double r[3] = {7000000, 1000000, 500000};
    const double rn = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    double largest = 0.0, worst = 0.0, estimate = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            CHECK(lm.a(i, j) == 0.0);
            CHECK(lm.a(i, j + 3) == (i == j ? doctest::Approx(1.0) : doctest::Approx(0.0)));
            CHECK(lm.a(i + 3, j + 3) == 0.0);
            const double g =
                mu / (rn * rn * rn) * (3.0 * r[i] * r[j] / (rn * rn) - (i == j ? 1.0 : 0.0));
            largest = std::max(largest, std::abs(g));
            worst = std::max(worst, std::abs(lm.a(i + 3, j) - g));
            estimate = std::max(estimate, lm.a_error(i + 3, j));
        }
    }
    MESSAGE("gravity gradient: largest difference "
            << worst / largest << " of the largest element, estimated " << estimate / largest);
    CHECK(worst < 1e-9 * largest);
    // The error estimates are small too.
    CHECK(estimate < 1e-9 * largest);

    // The thrust: dv/dt = F / m, and the specific force F / m.
    CHECK(lm.b(3, 0) == doctest::Approx(0.01).epsilon(1e-9));
    CHECK(std::abs(lm.b(4, 0)) < 1e-15);
    CHECK(lm.d(0, 0) == doctest::Approx(0.01).epsilon(1e-9));
    CHECK(lm.c(1, 1) == doctest::Approx(1.0).epsilon(1e-12));

    // The eigenvalues: +-sqrt(2) n, and +-i n twice, with n^2 = mu / r^3.
    const double nn = std::sqrt(mu / (rn * rn * rn));
    for (std::complex<double> v : {std::complex<double>(std::sqrt(2.0) * nn, 0.0),
                                   std::complex<double>(-std::sqrt(2.0) * nn, 0.0),
                                   std::complex<double>(0.0, nn), std::complex<double>(0.0, -nn)}) {
        CHECK(contains(lm.eigenvalues, v, 1e-6 * nn));
    }
    // The run is as it was.
    CHECK(sim.state() == before);
}

TEST_CASE("a spinning rigid body: the rotation coordinates and Euler's equations") {
    // Torque-free rotation about one principal axis. With the attitude as small rotations from
    // the attitude turning with the body, d(theta)/dt = -omega0 x theta + d(omega), and Euler's
    // equations give the wobble: lambda^2 = -W^2 (I1 - I2)(I1 - I3) / (I2 I3) about axis 1.
    auto spinning = [](int axis, double rate) {
        json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
          "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [4, 2, 1]},
                    "initial_state": {"position": {"local": {"altitude": 1000}},
                                      "attitude": {"euler": {"yaw": 0.3, "pitch": 0.2, "roll": 0.1}}},
                    "stop": "time >= 100"}})");
        json w = json::array({0.0, 0.0, 0.0});
        w[static_cast<std::size_t>(axis)] = rate;
        c["setup"]["initial_state"]["angular_velocity"] = {{"inertial", w}};
        return Simulation(build_model(c));
    };
    const double W = 0.7;
    const double inertia[3] = {4.0, 2.0, 1.0};
    for (int axis : {0, 1, 2}) {
        CAPTURE(axis);
        Simulation sim = spinning(axis, W);
        sim.advance_to(1.3); // anywhere along the motion
        LinearizeOptions o;
        o.states = {"state.rotation", "state.angular_velocity"};
        const LinearModel lm = sim.linearize(o);
        REQUIRE(lm.states.size() == 6);
        CHECK(lm.states[0] == "state.rotation.x");
        const auto w0 = sim.get_values("state.angular_velocity");
        // d(theta)/dt = -[w0 x] theta + d(omega)
        const double skew[3][3] = {{0, -w0[2], w0[1]}, {w0[2], 0, -w0[0]}, {-w0[1], w0[0], 0}};
        for (std::size_t i = 0; i < 3; ++i) {
            for (std::size_t j = 0; j < 3; ++j) {
                CHECK(lm.a(i, j) == doctest::Approx(-skew[i][j]).epsilon(1e-8).scale(1.0));
                CHECK(lm.a(i, j + 3) ==
                      doctest::Approx(i == j ? 1.0 : 0.0).epsilon(1e-8).scale(1.0));
                // The rotation does not change the torque-free rates.
                CHECK(std::abs(lm.a(i + 3, j)) < 1e-9);
            }
        }
        // Euler: I dw/dt = -w x I w, linearized.
        const int a1 = axis, a2 = (axis + 1) % 3, a3 = (axis + 2) % 3;
        const double i1 = inertia[a1], i2 = inertia[a2], i3 = inertia[a3];
        const double lambda2 = -W * W * (i1 - i2) * (i1 - i3) / (i2 * i3);
        const std::complex<double> wobble = std::sqrt(std::complex<double>(lambda2, 0.0));
        MESSAGE("spin about axis " << axis << ": wobble " << wobble);
        CHECK(contains(lm.eigenvalues, wobble, 1e-7));
        CHECK(contains(lm.eigenvalues, -wobble, 1e-7));
        CHECK(contains(lm.eigenvalues, {0.0, W}, 1e-7));
        CHECK(contains(lm.eigenvalues, {0.0, -W}, 1e-7));
    }
}

TEST_CASE("the F-16's linear model predicts its response to a small stick input") {
    const auto model = f16();
    Simulation trimmed(model);
    LinearizeOptions o;
    o.inputs = {"f16_control.longStk"};
    o.outputs = {"aero.alpha", "body.angular_velocity_earth.y", "aero.airspeed", "geo.altitude"};
    const LinearModel lm = trimmed.linearize(o);
    CHECK(lm.states.size() == 12);
    for (const json& mode : describe_modes(lm.eigenvalues)) {
        MESSAGE("mode " << mode.dump());
    }

    // The response of the nonlinear motion to a step of the stick, less the trimmed flight's,
    // against the linear model's: the difference shrinks as the square of the step.
    const std::vector<double> times{0.5, 1.0, 2.0, 3.0, 5.0};
    auto difference = [&](double du) {
        Simulation reference(model), moved(model);
        moved.set("f16_control.longStk", du);
        const auto linear = linear_response(lm, du, times);
        double worst = 0.0, size = 0.0;
        for (std::size_t k = 0; k < times.size(); ++k) {
            reference.advance_to(times[k]);
            moved.advance_to(times[k]);
            // Angle of attack and pitch rate, in their own units.
            for (std::size_t i = 0; i < 2; ++i) {
                const double nonlinear = moved.get(o.outputs[i]) - reference.get(o.outputs[i]);
                worst = std::max(worst, std::abs(nonlinear - linear[k][i]));
                size = std::max(size, std::abs(linear[k][i]));
            }
        }
        MESSAGE("stick " << du << ": largest response " << size << ", difference " << worst);
        return std::pair{worst, size};
    };
    const auto [e1, s1] = difference(0.004);
    const auto [e2, s2] = difference(0.002);
    CHECK(s1 > 0.0);
    CHECK(e1 < 0.02 * s1); // a small input, a small difference
    CHECK(e1 / e2 > 3.0);  // shrinking as the square of the input
    CHECK(e1 / e2 < 5.0);

    // The same model in the coordinates of flight mechanics: its outputs that are coordinates
    // become plain unit rows, and it predicts the same response.
    LinearizeOptions z = o;
    z.states = {"aero.airspeed",
                "aero.alpha",
                "aero.beta",
                "body.angular_velocity_earth.x",
                "body.angular_velocity_earth.y",
                "body.angular_velocity_earth.z",
                "body.roll",
                "body.pitch",
                "body.yaw",
                "geo.latitude",
                "geo.longitude",
                "geo.altitude"};
    const LinearModel lz = trimmed.linearize(z);
    REQUIRE(lz.states == z.states);
    const std::size_t alpha = index_of(lz.states, "aero.alpha");
    for (std::size_t j = 0; j < lz.states.size(); ++j) {
        CHECK(lz.c(0, j) == doctest::Approx(j == alpha ? 1.0 : 0.0).epsilon(1e-6).scale(1.0));
    }
    const auto in_x = linear_response(lm, 0.004, times);
    const auto in_z = linear_response(lz, 0.004, times);
    double worst = 0.0;
    for (std::size_t k = 0; k < times.size(); ++k) {
        for (std::size_t i = 0; i < 2; ++i) {
            worst = std::max(worst, std::abs(in_x[k][i] - in_z[k][i]));
        }
    }
    MESSAGE("difference between the two coordinates' responses " << worst << " of " << s1);
    CHECK(worst < 1e-4 * s1);
    // The pitch-rate row: d(alpha)/dt depends on q with a coefficient near 1.
    CHECK(lz.a(alpha, index_of(lz.states, "body.angular_velocity_earth.y")) ==
          doctest::Approx(1.0).epsilon(0.05));
}

TEST_CASE("linearizing leaves the run as it was, and explains what it cannot do") {
    const auto model = f16();
    Simulation a(model), b(model);
    a.advance_to(2.0);
    b.advance_to(2.0);
    LinearizeOptions o;
    o.inputs = {"f16_control.longStk"};
    o.outputs = {"aero.alpha"};
    (void)a.linearize(o);
    a.advance_to(10.0);
    b.advance_to(10.0);
    CHECK(a.state() == b.state());
    CHECK(a.get("aero.alpha") == b.get("aero.alpha"));

    auto fails = [&](const LinearizeOptions& bad, const std::string& text) {
        try {
            (void)a.linearize(bad);
            FAIL("no error for " << text);
        } catch (const Error& e) {
            CAPTURE(e.what());
            CHECK(std::string(e.what()).find(text) != std::string::npos);
        }
    };
    LinearizeOptions bad;
    bad.inputs = {"aero.alpha"};
    fails(bad, "inputs must be stored variables");
    bad = {};
    bad.states = {"aero.airspeed", "aero.alpha"};
    fails(bad, "2 coordinates for 12 states");
    bad = {};
    bad.states = {"state.attitude"};
    fails(bad, "three small rotations");
    bad = {};
    bad.outputs = {"no.such"};
    fails(bad, "unknown variable 'no.such'");
    bad = {};
    bad.states = {"aero.airspeed",
                  "aero.alpha",
                  "aero.beta",
                  "body.angular_velocity_earth.x",
                  "body.angular_velocity_earth.y",
                  "body.angular_velocity_earth.z",
                  "body.roll",
                  "body.pitch",
                  "body.yaw",
                  "geo.latitude",
                  "geo.longitude",
                  "aero.velocity_body.x"};
    fails(bad, "do not determine the state");
}
