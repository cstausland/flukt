// Milestone 8: actuators, controllers and callbacks.

#include <flukt/flukt.hpp>
#include <flukt/sim/config.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace flukt;

namespace {

/// A configuration without flight: the body rests in space over a flat Earth, so that only the
/// variables under test change.
json still(const char* extra) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": { "integrator": { "rtol": 1e-12, "atol": 1e-12 } }
    })json");
    return merge_settings(c, json::parse(extra));
}

} // namespace

TEST_CASE("a first-order actuator follows its command, within its rate and position limits") {
    Simulation sim = Simulation::from_config(still(R"json({"setup": {"models": {
        "lag": {"type": "actuator", "command": 1.0, "time_constant": 0.5},
        "limited": {"type": "actuator", "command": 1.0, "time_constant": 0.5, "rate_limit": 0.5},
        "stopped": {"type": "actuator", "command": 1.0, "time_constant": 0.5, "max": 0.3, "initial": 0.1}
    }}})json"));
    sim.advance_to(0.7);
    CHECK(sim.get("lag.position") == doctest::Approx(1.0 - std::exp(-0.7 / 0.5)).epsilon(1e-9));
    CHECK(sim.get("lag.rate") == doctest::Approx(std::exp(-0.7 / 0.5) / 0.5).epsilon(1e-9));
    // At the rate limit until (1 - x) / 0.5 falls to 0.5, at x = 0.75 and t = 1.5; then a lag.
    CHECK(sim.get("limited.position") == doctest::Approx(0.35).epsilon(1e-9));
    sim.advance_to(2.0);
    CHECK(sim.get("limited.position") ==
          doctest::Approx(1.0 - 0.25 * std::exp(-0.5 / 0.5)).epsilon(1e-8));
    // The command is limited to the maximum, which the position approaches from below.
    CHECK(sim.get("stopped.position") ==
          doctest::Approx(0.3 - 0.2 * std::exp(-2.0 / 0.5)).epsilon(1e-9));
    CHECK_THROWS_WITH((void)Simulation::from_config(still(R"json({"setup": {"models": {
        "a": {"type": "actuator", "command": 1.0, "order": 3}}}})json")),
                      doctest::Contains("expected 1 (a lag) or 2"));
}

TEST_CASE("a second-order actuator rings like a damped oscillator, and holds while it is off") {
    const double w = 20.0, zeta = 0.3;
    Simulation sim = Simulation::from_config(still(R"json({
        "setup": {"models": {"fin": {"type": "actuator", "order": 2, "command": 0.1,
                                     "natural_frequency": 20, "damping": 0.3},
                             "slow": {"type": "actuator", "order": 2, "command": 0.1,
                                      "natural_frequency": 20, "damping": 0.3, "rate_limit": 0.5}}},
        "phases": [{"name": "on", "until": "time >= 0.2"},
                   {"name": "off", "models": {"fin": {"active": false}, "slow": {"active": false}}}]
    })json"));
    sim.advance_to(0.15);
    const double wd = w * std::sqrt(1.0 - zeta * zeta);
    const double t = 0.15;
    const double expected =
        0.1 *
        (1.0 - std::exp(-zeta * w * t) *
                   (std::cos(wd * t) + zeta / std::sqrt(1.0 - zeta * zeta) * std::sin(wd * t)));
    CHECK(sim.get("fin.position") == doctest::Approx(expected).epsilon(1e-8));
    CHECK(sim.get("slow.velocity") <= 0.5 + 1e-9);
    sim.advance_to(0.2);
    const double held = sim.get("fin.position");
    sim.advance_to(1.0);
    CHECK(sim.get("fin.position") == held);
}

#ifdef FLUKT_WITH_LUA
TEST_CASE("controllers run on their schedule, and their outputs hold in between") {
    Simulation sim = Simulation::from_config(still(R"json({
        "run": { "lua": { "scripts": { "c": { "code": [
            "function sample() flukt.set('u', flukt.time()); flukt.set('runs', flukt.get('runs') + 1) end",
            "function irregular() flukt.set('late_runs', flukt.get('late_runs') + 1); return 0.25 end"
        ] } } } },
        "setup": {
            "variables": { "u": { "initial": -1 }, "runs": { "initial": 0 }, "late_runs": { "initial": 0 },
                           "area": { "initial": 0, "rate": "u" } },
            "controllers": { "sampler": { "lua": "sample", "rate": 10 } }
        },
        "phases": [
            { "name": "first", "until": "time >= 1.05" },
            { "name": "second", "controllers": { "late": { "lua": "irregular", "period": 1 } } }
        ]
    })json"));
    sim.advance_to(1.0);
    // Runs at 0, 0.1, ..., 1.0; u holds the time of the last run.
    CHECK(sim.get("runs") == 11.0);
    CHECK(sim.get("u") == doctest::Approx(1.0).epsilon(1e-14));
    // The integral of the held value: 0.1 * (0 + 0.1 + ... + 0.9).
    CHECK(sim.get("area") == doctest::Approx(0.45).epsilon(1e-12));
    // 'late' starts with its phase at 1.05, then asks for every 0.25 s instead of its period.
    sim.advance_to(1.6);
    CHECK(sim.get("late_runs") == 3.0); // 1.05, 1.30, 1.55
    CHECK(sim.get("runs") == 16.0);     // 1.1 ... 1.5 as well
}
#endif

TEST_CASE("a PID controller brings a lagging plant to its setpoint, within its limits") {
    // A second controller, after the PID in name order, keeps the largest output seen.
    auto callbacks = std::make_shared<Callbacks>();
    callbacks->controllers["largest"] = [](ActionContext& c) {
        c.set("most_u", std::max(c.get("most_u"), c.get("u")));
        return std::nan("");
    };
    SetupOptions options;
    options.callbacks = callbacks;
    Simulation sim(build_model(still(R"json({"setup": {
        "variables": { "u": { "initial": 0 }, "x": { "initial": 0, "rate": "u - x" },
                       "most_u": { "initial": 0 } },
        "controllers": {
            "hold": { "type": "pid", "rate": 50, "measurement": "x", "setpoint": 1,
                      "kp": 3, "ki": 2, "kd": 0.05, "max": 1.5, "output": "u" },
            "watch": { "callback": "largest", "rate": 50 }
        }
    }})json"),
                               "", options));
    sim.advance_to(20.0);
    CHECK(sim.get("x") == doctest::Approx(1.0).epsilon(1e-4));
    CHECK(sim.get("u") == doctest::Approx(1.0).epsilon(1e-4)); // the integral holds it there
    CHECK(sim.get("most_u") <= 1.5);
    CHECK(sim.get("most_u") == 1.5); // it saturated at the start
    CHECK(sim.get("hold.previous_time") == doctest::Approx(20.0).epsilon(1e-12));
    CHECK_THROWS_WITH(
        (void)Simulation::from_config(still(R"json({"setup": {"variables": {"u": {"initial": 0}},
        "controllers": {"c": {"type": "pid", "rate": 1, "output": "u"}}}})json")),
        doctest::Contains("needs \"measurement\""));
    CHECK_THROWS_WITH((void)Simulation::from_config(still(R"json({"setup": {"variables": {"u": "2"},
        "controllers": {"c": {"type": "pid", "rate": 1, "measurement": "time", "output": "u"}}}})json")),
                      doctest::Contains("must be a stored variable"));
    CHECK_THROWS_WITH(
        (void)Simulation::from_config(still(R"json({"setup": {"variables": {"u": {"initial": 0}},
        "controllers": {"c": {"type": "pid", "measurement": "time", "output": "u"}}}})json")),
        doctest::Contains("\"rate\" (runs per second) or \"period\""));
}

TEST_CASE("a PID controller waits until its measurement is first a number") {
    // The measurement is not a number until t = 0.25, as a sensor's before its first sample.
    Simulation sim = Simulation::from_config(still(R"json({"setup": {
        "variables": { "u": { "initial": 0.5 }, "seen": "if(time < 0.25, sqrt(-1), 2)" },
        "controllers": {
            "c": { "type": "pid", "rate": 10, "measurement": "seen", "setpoint": 1,
                   "kp": 1, "ki": 1, "kd": 1, "output": "u" }
        }
    }})json"));
    sim.advance_to(0.25);
    CHECK(sim.get("u") == 0.5);
    CHECK(std::isnan(sim.get("c.previous_time")));
    CHECK(sim.get("c.integral") == 0.0);
    // Its first run with a number is a first run: no integral, no derivative.
    sim.advance_to(0.31);
    CHECK(sim.get("c.previous_time") == doctest::Approx(0.3).epsilon(1e-12));
    CHECK(sim.get("u") == doctest::Approx(-1.0).epsilon(1e-12));
    CHECK(sim.get("c.integral") == 0.0);
}

TEST_CASE("the host program supplies functions and controllers as callbacks") {
    auto callbacks = std::make_shared<Callbacks>();
    callbacks->functions["square"] = [](std::span<const double> x) {
        CHECK(x.size() == 1);
        return x[0] * x[0];
    };
    callbacks->functions["fails"] = [](std::span<const double> x) -> double {
        if (x[0] > 0.15) {
            throw Error("out of range");
        }
        return x[0];
    };
    int calls = 0;
    callbacks->controllers["count"] = [&calls](ActionContext& c) {
        ++calls;
        c.set("count", c.get("count") + 1.0);
        if (c.time() >= 0.3) {
            c.stop("enough");
        }
        return std::nan("");
    };
    SetupOptions options;
    options.callbacks = callbacks;
    const json config = still(R"json({"setup": {
        "variables": { "t2": { "callback": "square", "inputs": ["time"] }, "count": { "initial": 0 } },
        "controllers": { "counter": { "callback": "count", "period": 0.1 } }
    }})json");
    Simulation sim(build_model(config, "", options));
    sim.run(); // a callback controller may end the run
    CHECK(sim.status().message == "enough");
    CHECK(sim.get("count") == 4.0);
    CHECK(calls == 4);
    CHECK(sim.get("t2") == doctest::Approx(sim.time() * sim.time()).epsilon(1e-14));

    json bad = config;
    bad["setup"]["variables"]["v"] = {{"callback", "fails"}, {"inputs", {"time"}}};
    bad["setup"]["events"] = {{"e", {{"when", "v > 10"}}}};
    Simulation failing(build_model(bad, "", options));
    failing.run();
    CHECK(failing.status().failed());
    CHECK(failing.status().message.find("the definition of v failed: out of range") !=
          std::string::npos);
    CHECK_THROWS_WITH(
        (void)build_model(still(R"json({"setup": {"variables": {"v": {"callback": "squar"}}}})json"), "",
                    options),
        doctest::Contains("Did you mean 'square'?"));
}

TEST_CASE("copies and batches carry the controllers' schedules and memory") {
    const json c = still(R"json({"setup": {
        "variables": { "u": { "initial": 0 }, "x": { "initial": 0, "rate": "u - x" } },
        "controllers": { "hold": { "type": "pid", "rate": 7, "measurement": "x", "setpoint": 1,
                                   "kp": 3, "ki": 2, "output": "u" } },
        "stop": "time >= 3"
    }})json");
    Simulation a = Simulation::from_config(c);
    a.advance_to(1.33);
    Simulation b = a;
    a.run();
    b.run();
    CHECK(a.get("x") == b.get("x"));
    CHECK(a.get("hold.integral") == b.get("hold.integral"));
    // A batch on threads gives what a single run straight to the end gives.
    Simulation straight = Simulation::from_config(c);
    straight.run();
    Batch batch(c);
    BatchOptions options;
    options.outputs = {"x"};
    options.threads = 3;
    for (const BatchResult& r : batch.run(std::vector<Variant>(6), options)) {
        CHECK(r.outputs[0] == straight.get("x"));
    }
}
