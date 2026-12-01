// Milestone 21, part 2: the state transition matrix and parameter sensitivities, against an
// analytic Kepler propagator and against differences of whole runs across switches.

#include <flukt/flukt.hpp>
#include <flukt/math/quat.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

using namespace flukt;

namespace {

using Vec6 = std::array<double, 6>;

/// Two-body motion over dt from (r0, v0), by Kepler's equation in the eccentric anomaly and
/// the f and g functions (elliptic orbits). An implementation independent of Flukt's.
Vec6 kepler(const Vec6& s, double dt, double mu) {
    const double r0v[3] = {s[0], s[1], s[2]};
    const double v0v[3] = {s[3], s[4], s[5]};
    const double r0 = std::sqrt(r0v[0] * r0v[0] + r0v[1] * r0v[1] + r0v[2] * r0v[2]);
    const double v2 = v0v[0] * v0v[0] + v0v[1] * v0v[1] + v0v[2] * v0v[2];
    const double a = 1.0 / (2.0 / r0 - v2 / mu);
    const double sigma0 = (r0v[0] * v0v[0] + r0v[1] * v0v[1] + r0v[2] * v0v[2]) / std::sqrt(mu);
    const double n = std::sqrt(mu / (a * a * a));
    double e = n * dt; // the change of the eccentric anomaly
    for (int i = 0; i < 100; ++i) {
        const double f =
            e + sigma0 / std::sqrt(a) * (1.0 - std::cos(e)) - (1.0 - r0 / a) * std::sin(e) - n * dt;
        const double df = 1.0 + sigma0 / std::sqrt(a) * std::sin(e) - (1.0 - r0 / a) * std::cos(e);
        const double step = f / df;
        e -= step;
        if (std::abs(step) < 1e-15) {
            break;
        }
    }
    const double r = a + (r0 - a) * std::cos(e) + sigma0 * std::sqrt(a) * std::sin(e);
    const double f = 1.0 - a / r0 * (1.0 - std::cos(e));
    const double g = dt + std::sqrt(a * a * a / mu) * (std::sin(e) - e);
    const double fdot = -std::sqrt(mu * a) / (r * r0) * std::sin(e);
    const double gdot = 1.0 - a / r * (1.0 - std::cos(e));
    Vec6 out{};
    for (int k = 0; k < 3; ++k) {
        out[static_cast<std::size_t>(k)] = f * r0v[k] + g * v0v[k];
        out[static_cast<std::size_t>(k + 3)] = fdot * r0v[k] + gdot * v0v[k];
    }
    return out;
}

std::size_t index_of(const std::vector<std::string>& names, const std::string& name) {
    const auto it = std::find(names.begin(), names.end(), name);
    REQUIRE(it != names.end());
    return static_cast<std::size_t>(it - names.begin());
}

const std::vector<std::string> motion_states{"state.position.x", "state.position.y",
                                             "state.position.z", "state.velocity.x",
                                             "state.velocity.y", "state.velocity.z"};

/// A flight with switches of every kind: a powered phase that ends when the vehicle reaches
/// 300 m (the time depends on the state), a coast that begins by cutting the horizontal
/// velocity (a jump of the state), an apogee event of two comparisons that opens a drag
/// device, and a last phase that begins at a fixed time.
json switching_flight(bool sensitivities) {
    json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"motion": "3dof", "vehicle": {"mass": 10},
                "variables": {"thrust": {"initial": 160}, "drag_k": {"initial": 0.004},
                              "brake": {"initial": 0}},
                "models": {"gravity": {"type": "constant"},
                           "push": {"type": "force", "frame": "ned",
                                    "components": ["0.3 * thrust", "0.1 * thrust", "-thrust"]}},
                "initial_state": {"position": {"local": {"altitude": 0}},
                                  "velocity": {"ned": [1, 0.5, -2]}},
                "integrator": {"method": "dop853", "rtol": 1e-12, "atol": 1e-12},
                "events": {"apogee": {"when": "geo.velocity_ned.z > 0 && geo.speed > 1",
                                      "set": {"brake": 0.02}}},
                "stop": "time >= 25"},
      "phases": [
        {"name": "burn", "until": "geo.altitude >= 300"},
        {"name": "coast",
         "models": {"push": null,
                    "drag": {"type": "force", "frame": "ned",
                             "components": ["-(drag_k + brake) * geo.velocity_ned.x * geo.speed",
                                            "-(drag_k + brake) * geo.velocity_ned.y * geo.speed",
                                            "-(drag_k + brake) * geo.velocity_ned.z * geo.speed"]}},
         "at_start": {"state.velocity.x": "0.8 * state.velocity.x"},
         "until": "time >= 18"},
        {"name": "glide"}]})");
    if (sensitivities) {
        c["run"]["sensitivities"] = {{"parameters", {"thrust", "drag_k"}}};
    }
    return c;
}

} // namespace

TEST_CASE("the state transition matrix of a Kepler orbit") {
    const double mu = 3.986004418e14;
    json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial",
              "sensitivities": {"parameters": ["gm"]}},
      "setup": {"motion": "3dof", "vehicle": {"mass": 100},
                "variables": {"gm": {"initial": 3.986004418e14}},
                "models": {"gravity": {"type": "point_mass", "mu": "gm"}},
                "initial_state": {"position": {"cartesian": [7000000, 1000000, 500000]},
                                  "velocity": {"cartesian": [-500, 7400, 1000]}},
                "integrator": {"method": "dop853", "rtol": 1e-13, "atol": 1e-9},
                "stop": "time >= 8000"}})");
    Simulation sim(build_model(c));
    REQUIRE(sim.has_sensitivities());
    REQUIRE(sim.run().finished());
    const Sensitivities s = sim.sensitivities();
    CHECK(s.start_time == 0.0);
    CHECK(s.time == doctest::Approx(8000.0));

    const Vec6 x0{7000000, 1000000, 500000, -500, 7400, 1000};
    double worst = 0.0, largest = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
        const double h = j < 3 ? 1.0 : 1e-3;
        Vec6 up = x0, down = x0;
        up[j] += h;
        down[j] -= h;
        const Vec6 a = kepler(up, 8000.0, mu), b = kepler(down, 8000.0, mu);
        for (std::size_t i = 0; i < 6; ++i) {
            const double exact = (a[i] - b[i]) / (2.0 * h);
            const double ours = s.state_transition(index_of(s.states, motion_states[i]),
                                                   index_of(s.states, motion_states[j]));
            // Compare in metres and metres per second for a change of 1 m or 1 mm/s.
            const double unit = j < 3 ? 1.0 : 1e-3;
            worst = std::max(worst, std::abs(ours - exact) * unit);
            largest = std::max(largest, std::abs(exact) * unit);
        }
    }
    MESSAGE("Kepler: largest difference " << worst << " of " << largest);
    CHECK(worst < 1e-6 * largest);

    // The sensitivity to the gravitational parameter.
    const double h = mu * 1e-7;
    const Vec6 a = kepler(x0, 8000.0, mu + h), b = kepler(x0, 8000.0, mu - h);
    double worst_mu = 0.0, largest_mu = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        const double exact = (a[i] - b[i]) / (2.0 * h);
        const double ours = s.parameter_sensitivity(index_of(s.states, motion_states[i]), 0);
        worst_mu = std::max(worst_mu, std::abs(ours - exact));
        largest_mu = std::max(largest_mu, std::abs(exact));
    }
    MESSAGE("Kepler: sensitivity to mu within " << worst_mu / largest_mu);
    CHECK(worst_mu < 1e-7 * largest_mu);
}

TEST_CASE("sensitivities across phase changes, jumps and events, against whole runs") {
    const auto with = build_model(switching_flight(true));
    const auto without = build_model(switching_flight(false));
    Simulation sim(with);
    REQUIRE(sim.run().finished());
    const Sensitivities s = sim.sensitivities();
    for (const std::string& note : s.notes) {
        MESSAGE("note: " << note);
    }
    CHECK(s.notes.empty());
    // The run is the same with and without them, bit for bit.
    Simulation plain(without);
    REQUIRE(plain.run().finished());
    CHECK(plain.state() == sim.state());
    // The switches happened.
    bool coast = false, glide = false, apogee = false;
    for (const LogEntry& e : sim.events()) {
        coast = coast || e.text.find("phase 'coast' started") != std::string::npos;
        glide = glide || e.text.find("phase 'glide' started") != std::string::npos;
        apogee = apogee || e.text.find("event 'apogee'") != std::string::npos;
    }
    CHECK(coast);
    CHECK(glide);
    CHECK(apogee);

    // The state at the end for a changed start, or changed parameters.
    const std::vector<std::string> names = plain.state_names();
    auto final_state = [&](std::size_t j, double dx, const std::string& parameter, double dp) {
        std::vector<std::pair<std::string, double>> start;
        if (!parameter.empty()) {
            Simulation probe(without);
            start.emplace_back(parameter, probe.get(parameter) + dp);
        }
        Simulation run(without, start);
        if (dx != 0.0) {
            std::vector<double> y = run.state();
            y[index_of(names, motion_states[j])] += dx;
            run.set_state(y);
        }
        REQUIRE(run.run().finished());
        std::vector<double> out;
        for (const std::string& n : motion_states) {
            out.push_back(run.get(n));
        }
        return out;
    };
    // Steps large enough that the runs' own errors (events located to 1e-12 s) do not show,
    // small enough that the motion is linear across them.
    double worst = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
        const double h = j < 3 ? 0.1 : 0.01;
        const auto up = final_state(j, h, "", 0.0);
        const auto down = final_state(j, -h, "", 0.0);
        for (std::size_t i = 0; i < 6; ++i) {
            const double fd = (up[i] - down[i]) / (2.0 * h);
            const double ours = s.state_transition(index_of(s.states, motion_states[i]),
                                                   index_of(s.states, motion_states[j]));
            CAPTURE(i);
            CAPTURE(j);
            CHECK(ours == doctest::Approx(fd).epsilon(1e-6).scale(1.0));
            worst = std::max(worst, std::abs(ours - fd) / std::max(1.0, std::abs(fd)));
        }
    }
    MESSAGE("state transition against whole runs: " << worst);
    for (std::size_t k = 0; k < 2; ++k) {
        const std::string p = s.parameters[k];
        const double value = Simulation(without).get(p);
        const double h = 1e-4 * value; // the response to thrust is markedly nonlinear
        const auto up = final_state(0, 0.0, p, h);
        const auto down = final_state(0, 0.0, p, -h);
        for (std::size_t i = 0; i < 6; ++i) {
            const double fd = (up[i] - down[i]) / (2.0 * h);
            const double ours = s.parameter_sensitivity(index_of(s.states, motion_states[i]), k);
            CAPTURE(p);
            CAPTURE(i);
            CHECK(std::abs(ours - fd) <= 1e-6 * std::max(1.0, std::abs(fd)));
        }
    }
}

TEST_CASE("the state transition of a spinning body, with the attitude as rotations") {
    auto build = [](bool sensitivities) {
        json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
          "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [4, 2, 1]},
                    "initial_state": {"position": {"local": {"altitude": 1000}},
                                      "attitude": {"euler": {"yaw": 0.3, "pitch": 0.2, "roll": 0.1}},
                                      "angular_velocity": {"inertial": [0.7, 0.05, 0.02]}},
                    "integrator": {"method": "dop853", "rtol": 1e-12, "atol": 1e-12},
                    "stop": "time >= 6"}})");
        if (sensitivities) {
            c["run"]["sensitivities"] = json::object();
        }
        return build_model(c);
    };
    Simulation sim(build(true));
    REQUIRE(sim.run().finished());
    const Sensitivities s = sim.sensitivities();
    const auto plain_model = build(false);
    Simulation reference(plain_model);
    REQUIRE(reference.run().finished());
    const std::vector<std::string> names = reference.state_names();
    const std::size_t q = index_of(names, "state.attitude.w");
    const Quat q_end = normalized(Quat::load(reference.state().data() + q));
    const std::vector<std::string> coords{"state.rotation.x",         "state.rotation.y",
                                          "state.rotation.z",         "state.angular_velocity.x",
                                          "state.angular_velocity.y", "state.angular_velocity.z"};
    // The end of a run started with a small rotation, or a changed rate, as rotations from the
    // reference attitude and changes of the rate.
    auto end_of = [&](std::size_t j, double dx) {
        Simulation run(plain_model);
        std::vector<double> y = run.state();
        if (j < 3) {
            Vec3 theta{};
            (j == 0 ? theta.x : (j == 1 ? theta.y : theta.z)) = dx;
            const double a = norm(theta);
            (normalized(Quat::load(y.data() + q)) * from_axis_angle(theta / a, a))
                .store(y.data() + q);
        } else {
            y[index_of(names, coords[j])] += dx;
        }
        run.set_state(y);
        REQUIRE(run.run().finished());
        const Quat qe = normalized(Quat::load(run.state().data() + q));
        Quat d = conjugate(q_end) * qe;
        if (d.w < 0.0) {
            d = d * -1.0;
        }
        const Vec3 rot = 2.0 * d.vector_part(); // small angles
        const auto w = run.get_values("state.angular_velocity");
        return std::vector<double>{rot.x, rot.y, rot.z, w[0], w[1], w[2]};
    };
    double worst = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
        const double h = 1e-6;
        const auto up = end_of(j, h);
        const auto down = end_of(j, -h);
        for (std::size_t i = 0; i < 6; ++i) {
            const double fd = (up[i] - down[i]) / (2.0 * h);
            const double ours =
                s.state_transition(index_of(s.states, coords[i]), index_of(s.states, coords[j]));
            worst = std::max(worst, std::abs(ours - fd));
        }
    }
    MESSAGE("spinning body: largest difference " << worst);
    CHECK(worst < 1e-5);
}

TEST_CASE("sensitivities can start at any time, and say what they need") {
    Simulation sim(build_model(switching_flight(false)));
    CHECK_FALSE(sim.has_sensitivities());
    CHECK_THROWS_WITH_AS((void)sim.sensitivities(), doctest::Contains("were not started"), Error);
    sim.advance_to(5.0);
    sim.start_sensitivities({"thrust"});
    const Sensitivities s0 = sim.sensitivities();
    CHECK(s0.start_time == 5.0);
    CHECK(max_abs(s0.state_transition - Matrix::identity(s0.states.size())) == 0.0);
    CHECK(max_abs(s0.parameter_sensitivity) == 0.0);
    CHECK_THROWS_WITH_AS((void)sim.start_sensitivities({"geo.altitude"}),
                         doctest::Contains("must be stored variables"), Error);
    json bad = switching_flight(false);
    bad["run"]["sensitivities"] = {{"parameters", {"no.such"}}};
    CHECK_THROWS_WITH_AS((void)build_model(bad), doctest::Contains("unknown variable 'no.such'"),
                         ConfigError);
    // A copy carries them on.
    sim.advance_to(10.0);
    Simulation copy = sim.clone();
    sim.advance_to(20.0);
    copy.advance_to(20.0);
    CHECK(max_abs(sim.sensitivities().state_transition - copy.sensitivities().state_transition) ==
          0.0);
}
