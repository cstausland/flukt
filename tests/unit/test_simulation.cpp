// Simulations with known answers, and the behaviour of the Simulation API.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <cstdio>
#include <numbers>

using namespace flukt;

namespace {

constexpr double pi = std::numbers::pi;
constexpr double g0 = 9.80665;

Simulation make(const char* text) {
    return Simulation::from_text(text);
}

} // namespace

TEST_CASE("ballistic flight in vacuum over a flat Earth lands where the parabola says") {
    Simulation sim = make(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "launch": { "speed": 100, "azimuth": 0, "elevation": 0.7 } } },
            "models": { "gravity": { "type": "constant" } },
            "stop": "geo.altitude < 0"
        }
    })");
    const RunStatus& s = sim.run();
    REQUIRE(s.finished());
    const double t_flight = 2 * 100 * std::sin(0.7) / g0;
    const double range = 100 * 100 * std::sin(1.4) / g0;
    CHECK(sim.time() == doctest::Approx(t_flight).epsilon(1e-10));
    CHECK(sim.get("state.position.x") == doctest::Approx(range).epsilon(1e-9));
    CHECK(std::abs(sim.get("geo.altitude")) < 1e-8);
    CHECK(sim.get("launch.slant_range") == doctest::Approx(range).epsilon(1e-9));
}

TEST_CASE("a falling body with drag approaches the analytic speed") {
    // Constant density: v(t) = vt tanh(g t / vt), vt = sqrt(2 m g / (rho S cd)).
    Simulation sim = make(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 50000 } } },
            "vehicle": { "mass": 10, "reference_area": 0.1 },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "custom", "density": 1.225, "pressure": 101325, "temperature": 288.15 },
                "drag": { "type": "drag_only", "cd": 0.5 }
            },
            "integrator": { "rtol": 1e-11, "atol": 1e-9 }
        }
    })");
    const double vt = std::sqrt(2 * 10 * g0 / (1.225 * 0.1 * 0.5));
    for (double t : {1.0, 5.0, 20.0}) {
        sim.advance_to(t);
        CHECK(sim.time() == t);
        CHECK(sim.get("geo.speed") == doctest::Approx(vt * std::tanh(g0 * t / vt)).epsilon(1e-9));
    }
    CHECK(sim.get("aero.mach") ==
          doctest::Approx(sim.get("geo.speed") / std::sqrt(1.4 * 287.0531 * 288.15)).epsilon(1e-4));
}

TEST_CASE("a vertical rocket in vacuum follows the rocket equation") {
    Simulation sim = make(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "attitude": { "launch": { "azimuth": 0, "elevation": 1.5707963267948966 } } },
            "vehicle": { "mass": { "initial": 100, "rate": "-thrust.mass_flow" } },
            "models": {
                "gravity": { "type": "constant" },
                "thrust": { "type": "thrust", "reference_force": 3000, "specific_impulse": 250 }
            },
            "integrator": { "rtol": 1e-12, "atol": 1e-10 }
        }
    })");
    sim.advance_to(10.0);
    const double mdot = 3000 / (250 * g0);
    const double m = 100 - mdot * 10;
    CHECK(sim.get("vehicle.mass") == doctest::Approx(m).epsilon(1e-12));
    const double v = 250 * g0 * std::log(100 / m) - g0 * 10;
    CHECK(-sim.get("state.velocity.z") == doctest::Approx(v).epsilon(1e-10));
    CHECK(sim.get("geo.flight_path_angle") == doctest::Approx(pi / 2));
}

TEST_CASE("a circular orbit returns to its start after one period") {
    const double r = 7.0e6;
    const double v = std::sqrt(earth_mu / r);
    const double period = 2 * pi * r / v;
    json config = json::parse(R"({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_inertial" },
        "setup": {
            "models": { "gravity": { "type": "point_mass" } },
            "integrator": { "rtol": 1e-12, "atol": 1e-6 }
        }
    })");
    config["setup"]["initial_state"]["position"]["cartesian"] = {r, 0.0, 0.0};
    config["setup"]["initial_state"]["velocity"]["cartesian"] = {0.0, v, 0.0};
    char stop[64];
    std::snprintf(stop, sizeof stop, "time >= %.17g", period);
    config["setup"]["stop"] = stop;
    Simulation sim = Simulation::from_config(config);
    REQUIRE(sim.run().finished());
    CHECK(sim.time() == doctest::Approx(period).epsilon(1e-12));
    CHECK(std::abs(sim.get("state.position.x") - r) < 1e-3);
    CHECK(std::abs(sim.get("state.position.y")) < 1e-2);
    // Only the gravity and the equations of motion are needed; the frame block is left out.
    CHECK(sim.model().phases[0].derivative.size() == 2);
}

TEST_CASE("phases inherit settings, end exactly at phase times, and switch models off") {
    Simulation sim = make(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "attitude": { "launch": { "azimuth": 0, "elevation": 1.2 } } },
            "vehicle": { "mass": 50 },
            "models": {
                "gravity": { "type": "constant" },
                "thrust": { "type": "thrust", "reference_force": 2000 }
            },
            "record": { "track": { "variables": ["time", "geo.altitude", "thrust.magnitude"], "every": 0.5 } }
        },
        "phases": [
            { "name": "boost", "motion": { "type": "3dof", "attitude": "launch" }, "until": "phase.time >= 2.25" },
            { "name": "coast", "models": { "thrust": { "active": false } }, "until": "geo.altitude < 0" }
        ]
    })");
    REQUIRE(sim.run().finished());
    const auto& log = sim.events();
    bool boost_end = false;
    for (const LogEntry& e : log) {
        if (e.text.find("phase 'boost' ended") != std::string::npos) {
            CHECK(e.time == 2.25);
            boost_end = true;
        }
    }
    CHECK(boost_end);
    CHECK(sim.phase() == "coast");
    CHECK(sim.get("thrust.magnitude") == 0.0);

    const Recording& rec = sim.results("track");
    const auto& t = rec.column("time");
    const auto& thrust = rec.column("thrust.magnitude");
    REQUIRE(rec.rows() > 10);
    CHECK(t.front() == 0.0);
    // Rows every 0.5 s, plus two rows at the phase change (end of boost, start of coast).
    int at_change = 0;
    for (std::size_t i = 0; i < t.size(); ++i) {
        if (t[i] == 2.25) {
            ++at_change;
        }
    }
    CHECK(at_change == 2);
    CHECK(thrust[1] == 2000.0);
    CHECK(thrust.back() == 0.0);
    CHECK(std::abs(rec.column("geo.altitude").back()) < 1e-6);
    // The resolved settings of coast show inherited and changed values.
    const json coast = sim.resolved_config("coast");
    CHECK(coast["settings"]["models"]["thrust"]["reference_force"] == 2000);
    CHECK(coast["settings"]["models"]["thrust"]["active"] == false);
}

TEST_CASE("stored variables can be set between steps, and clones run independently") {
    Simulation sim = make(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 1000 } } },
            "variables": { "push": { "initial": 0 } },
            "vehicle": { "mass": 1 },
            "models": {
                "gravity": { "type": "constant" },
                "lift": { "type": "force", "frame": "ned", "components": [0, 0, "-push"] }
            }
        }
    })");
    sim.advance_to(1.0);
    const double z1 = sim.get("state.position.z");
    CHECK(z1 == doctest::Approx(-1000 + 0.5 * g0).epsilon(1e-12));
    Simulation copy = sim.clone();
    copy.set("push", g0); // cancels gravity from now on
    copy.advance_to(2.0);
    sim.advance_to(2.0);
    CHECK(copy.get("state.velocity.z") == doctest::Approx(g0).epsilon(1e-12));
    CHECK(sim.get("state.velocity.z") == doctest::Approx(2 * g0).epsilon(1e-12));
    CHECK_THROWS_WITH((void)sim.set("lift.components.x", 1.0), doctest::Contains("cannot be assigned"));
    CHECK_THROWS_WITH((void)sim.get("state.velocity"), doctest::Contains("use get_values"));
    CHECK(sim.get_values("state.velocity").size() == 3);
}

TEST_CASE("configuration mistakes give clear messages") {
    auto fails = [](const std::string& text, const std::string& part) {
        CAPTURE(part);
        try {
            (void)Simulation::from_text(text);
            FAIL("expected an error");
        } catch (const ConfigError& e) {
            CHECK(std::string(e.what()).find(part) != std::string::npos);
            if (std::string(e.what()).find(part) == std::string::npos) {
                MESSAGE(std::string(e.what()));
            }
        }
    };
    const std::string head =
        R"({"format_version": 1, "run": {"central_body": "flat_earth"}, "setup": )";
    fails(head + R"({"models": {"thrust": {"type": "thrust", "reference_force": 10}}}})",
          "vehicle.mass is needed by the equations of motion, but it is not set. Set \"mass\" "
          "under \"vehicle\".");
    fails(
        head +
            R"({"vehicle": {"mass": 1, "reference_area": 1}, "models": {"drag": {"type": "drag_only", "cd": 1}}}})",
        "aero.dynamic_pressure is needed by model 'drag', but the aero.* variables need an "
        "atmosphere model");
    fails(head + R"({"models": {"g": {"type": "constant"}}}})", "must be named \"gravity\"");
    fails(head + R"({"models": {"gravity": {"type": "constnat"}}}})", "Did you mean 'constant'?");
    fails(head + R"({"models": {"gravity": {"type": "j2"}}}})", "needs a round central body");
    fails(head + R"({"models": {"gravity": {"type": "constant", "gg": 1}}}})", "unknown key 'gg'");
    fails(head + R"({"vehicle": {"mass": 1, "masss": 2}}})", "Did you mean 'mass'?");
    fails(head + R"({}, "phases": [{"name": "a", "until": {"when": "time > 1", "next": "bb"}}]})",
          "there is no phase named 'bb'");
    fails(head + R"({"vehicle": {"mass": 1}, "models": {"thrust": {"type": "thrust"}}}})",
          "thrust.reference_force is needed by model 'thrust', but it is not set. Set "
          "\"reference_force\" in model 'thrust'.");
    fails(head + R"({"vehicle": {"mass": {"initial": 1, "rate": "-thrust.mass_flow"}},
                     "models": {"thrust": {"type": "thrust", "reference_force": 5}}}})",
          "Set \"propellant_flow\" or \"specific_impulse\"");
    fails(head + R"({"stop": "geo.latitude > 1"}})", "a flat Earth has no latitude");
    fails(head + R"({"controllers": {"c": {"type": "pidd", "rate": 1}}}})", "Did you mean 'pid'?");
    fails(R"({"run": {}})", "format_version");
    fails(head + R"({"integrator": {"method": "rk45"}}})", "unknown method 'rk45'");
}

TEST_CASE("a table looked up outside its range stops the run with an explanation") {
    Simulation sim = make(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 1 },
            "models": {
                "gravity": { "type": "constant" },
                "push": { "type": "force", "frame": "ned",
                          "components": [0, 0, { "table": { "axes": [[0, 1]], "values": [0, -5] }, "inputs": ["time"] }] }
            }
        }
    })");
    const RunStatus& s = sim.advance_to(3.0);
    REQUIRE(s.failed());
    CHECK(s.message.find("input time = ") != std::string::npos);
    CHECK(s.message.find("outside [0, 1]") != std::string::npos);
}

TEST_CASE("run refuses a configuration that cannot end") {
    Simulation sim = make(R"({"format_version": 1, "run": {"central_body": "flat_earth"}})");
    CHECK_THROWS_WITH((void)sim.run(), doctest::Contains("never ends by itself"));
    sim.advance_to(1.5);
    CHECK(sim.time() == 1.5);
}
