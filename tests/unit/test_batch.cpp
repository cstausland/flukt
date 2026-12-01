// Milestone 6: batch runs, Monte Carlo, and what optimisers need.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double g0 = 9.80665;

// A ballistic flight over a flat Earth whose launch is given by stored variables.
const char* ballistic = R"json({
    "format_version": 1,
    "run": { "central_body": "flat_earth" },
    "setup": {
        "variables": { "speed": { "initial": 100 }, "elevation": { "initial": 0.7 } },
        "initial_state": { "velocity": { "launch": { "speed": "speed", "azimuth": 0, "elevation": "elevation" } } },
        "models": { "gravity": { "type": "constant" } },
        "events": { "apogee": { "when": "state.velocity.z >= 0" } },
        "stop": "geo.altitude < 0"
    }
})json";

double range(double v, double el) {
    return v * v * std::sin(2 * el) / g0;
}

} // namespace

TEST_CASE("the initial state can use stored variables, and runs can start from other values") {
    const auto model = build_model(json::parse(ballistic));
    Simulation a(model);
    a.run();
    CHECK(a.get("state.position.x") == doctest::Approx(range(100, 0.7)).epsilon(1e-9));
    Simulation b(model, {{"elevation", 0.4}, {"speed", 80}});
    b.run();
    CHECK(b.get("state.position.x") == doctest::Approx(range(80, 0.4)).epsilon(1e-9));
    CHECK(b.get("elevation") == 0.4);
    CHECK_THROWS_WITH((void)Simulation(model, {{"geo.altitude", 3}}),
                      doctest::Contains("cannot be given a starting value"));
    CHECK_THROWS_WITH((void)Simulation(model, {{"state.position.x", 3}}),
                      doctest::Contains("setup.initial_state"));
    CHECK_THROWS_WITH(
        (void)Simulation::from_text(R"json({"format_version": 1, "run": {"central_body": "flat_earth"},
        "setup": {"initial_state": {"position": {"local": {"altitude": "geo.altitude + 1"}}}}})json"),
        doctest::Contains("but not 'geo.altitude'"));
}

TEST_CASE("table values can be stored variables, such as the nodes of a pitch program") {
    const auto model = build_model(json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "variables": {
                "node_0": { "initial": 1.0 }, "node_1": { "initial": 3.0 },
                "program": { "table": { "axes": [[0, 10, 20]], "values": ["node_0", "node_1", 5.0] },
                             "inputs": ["time"], "value_scale": 2 }
            }
        }
    })json"));
    Simulation sim(model, {{"node_1", 4.0}});
    sim.advance_to(5.0);
    CHECK(sim.get("program") == doctest::Approx(2 * (1.0 + 0.5 * (4.0 - 1.0))));
    sim.advance_to(15.0);
    CHECK(sim.get("program") == doctest::Approx(0.5 * (2 * 4.0) + 0.5 * (2 * 5.0)));
    CHECK_THROWS_WITH(
        (void)Simulation::from_text(R"json({"format_version": 1, "run": {"central_body": "flat_earth"},
        "setup": {"variables": {"k": 2, "t": {"table": {"axes": [[0, 1]], "values": ["k", 1]}, "inputs": ["time"]}}}})json"),
        doctest::Contains("must be a stored variable"));
}

TEST_CASE("three degrees of freedom can follow commanded pitch and yaw") {
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 10 },
            "models": { "thrust": { "type": "thrust", "reference_force": 100 } },
            "motion": { "type": "3dof", "attitude": "command", "pitch": "0.3", "yaw": 1.0 }
        }
    })json");
    const std::vector<double> x = sim.get_values("body.x_axis");
    CHECK(x[0] == doctest::Approx(std::cos(0.3) * std::cos(1.0)));
    CHECK(x[1] == doctest::Approx(std::cos(0.3) * std::sin(1.0)));
    CHECK(x[2] == doctest::Approx(-std::sin(0.3)));
    CHECK_THROWS_WITH(
        (void)Simulation::from_text(R"json({"format_version": 1, "run": {"central_body": "flat_earth"},
        "setup": {"vehicle": {"mass": 1}, "models": {"thrust": {"type": "thrust", "reference_force": 1}},
                  "motion": {"type": "3dof", "attitude": "command", "pitch": 0.1}}})json"),
        doctest::Contains("Give \"yaw\" in \"motion\""));
}

TEST_CASE("orbit outputs describe the osculating orbit in both integration frames") {
    const double r = 6878137.0, v = std::sqrt(earth_mu / r);
    for (const char* frame : {"earth_inertial", "earth_fixed"}) {
        CAPTURE(frame);
        json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
            "setup": {"models": {"gravity": {"type": "point_mass"}}}})json");
        c["run"]["integration_frame"] = frame;
        const bool fixed = std::string(frame) == "earth_fixed";
        // A polar circular orbit: in the rotating frame, subtract the ground's motion.
        c["setup"]["initial_state"]["position"]["cartesian"] = {r, 0.0, 0.0};
        c["setup"]["initial_state"]["velocity"]["cartesian"] = {
            0.0, fixed ? -earth_rotation_rate * r : 0.0, v};
        Simulation sim = Simulation::from_config(c);
        // At the start, the formulas alone.
        CHECK(sim.get("orbit.eccentricity") < 1e-12);
        CHECK(sim.get("orbit.semi_major_axis") == doctest::Approx(r).epsilon(1e-12));
        CHECK(sim.get("orbit.periapsis_altitude") == doctest::Approx(r - wgs84.a).epsilon(1e-9));
        CHECK(sim.get("orbit.apoapsis_altitude") == doctest::Approx(r - wgs84.a).epsilon(1e-9));
        CHECK(sim.get("orbit.inclination") == doctest::Approx(std::numbers::pi / 2).epsilon(1e-12));
        CHECK(sim.get("orbit.inertial_speed") == doctest::Approx(v).epsilon(1e-12));
        CHECK(sim.get("orbit.specific_energy") ==
              doctest::Approx(-earth_mu / (2 * r)).epsilon(1e-12));
        // After a sixth of an orbit, within the integration tolerance.
        sim.advance_to(1000.0);
        CHECK(sim.get("orbit.eccentricity") < 1e-6);
        CHECK(sim.get("orbit.semi_major_axis") == doctest::Approx(r).epsilon(1e-7));
        CHECK(sim.get("orbit.inclination") == doctest::Approx(std::numbers::pi / 2).epsilon(1e-9));
    }
    // An escape orbit has no apoapsis.
    json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
        "setup": {"models": {"gravity": {"type": "point_mass"}}}})json");
    c["setup"]["initial_state"]["position"]["cartesian"] = {r, 0.0, 0.0};
    c["setup"]["initial_state"]["velocity"]["cartesian"] = {0.0, 1.5 * v, 0.0};
    Simulation escape = Simulation::from_config(c);
    CHECK(escape.get("orbit.eccentricity") > 1.0);
    CHECK(std::isinf(escape.get("orbit.apoapsis_altitude")));
}

TEST_CASE("state, derivatives and restarts for multiple shooting and collocation") {
    Simulation sim = Simulation::from_text(ballistic);
    CHECK(sim.state_names() == std::vector<std::string>{"state.position.x", "state.position.y",
                                                        "state.position.z", "state.velocity.x",
                                                        "state.velocity.y", "state.velocity.z"});
    sim.advance_to(2.0);
    const std::vector<double> y = sim.state();
    const std::vector<double> d = sim.derivative();
    CHECK(d[0] == y[3]);
    CHECK(d[5] == doctest::Approx(g0));
    // At another state, without changing the simulation.
    const std::vector<double> other{0, 0, -10, 5, 6, 7};
    const std::vector<double> d2 = sim.derivative(9.0, other);
    CHECK(d2[0] == 5.0);
    CHECK(d2[2] == 7.0);
    CHECK(sim.state() == y);
    CHECK(sim.time() == 2.0);
    // Start a segment from a chosen state and time.
    sim.set_state({0, 0, -500, 10, 0, 0});
    sim.restart(50.0, "main");
    sim.advance_to(51.0);
    CHECK(sim.get("state.position.x") == doctest::Approx(10.0));
    CHECK(sim.get("state.position.z") == doctest::Approx(-500 + 0.5 * g0));
}

TEST_CASE("a batch gives the same results as single runs, with any number of threads") {
    Batch batch(json::parse(ballistic));
    std::vector<Variant> variants;
    for (int i = 0; i < 40; ++i) {
        variants.push_back({{{"elevation", 0.2 + 0.03 * i}}, nullptr});
    }
    variants.push_back({{{"no_such_variable", 1.0}}, nullptr});
    BatchOptions options;
    options.outputs = {"state.position", "time"};
    options.event_outputs = {"geo.altitude"};
    options.threads = 1;
    const auto one = batch.run(variants, options);
    options.threads = 4;
    const auto four = batch.run(variants, options);
    REQUIRE(one.size() == 41);
    CHECK(batch.output_columns(options.outputs) ==
          std::vector<std::string>{"state.position.x", "state.position.y", "state.position.z",
                                   "time"});
    for (int i = 0; i < 40; ++i) {
        CAPTURE(i);
        REQUIRE(one[static_cast<std::size_t>(i)].status.finished());
        CHECK(one[static_cast<std::size_t>(i)].outputs ==
              four[static_cast<std::size_t>(i)].outputs);
        CHECK(one[static_cast<std::size_t>(i)].outputs[0] ==
              doctest::Approx(range(100, 0.2 + 0.03 * i)).epsilon(1e-9));
    }
    // The failing variant fails alone.
    CHECK(one[40].status.failed());
    CHECK(one[40].status.message.find("no_such_variable") != std::string::npos);
    // Event outputs: the apogee entry carries the apogee height.
    bool found = false;
    for (const LogEntry& e : one[0].events) {
        if (e.text.find("apogee") != std::string::npos) {
            const double vz = 100 * std::sin(0.2);
            CHECK(e.values.at(0) == doctest::Approx(vz * vz / (2 * g0)).epsilon(1e-9));
            found = true;
        }
    }
    CHECK(found);
}

TEST_CASE("overlays change anything, at the cost of a new setup per run") {
    Batch batch(json::parse(ballistic));
    BatchOptions options;
    options.outputs = {"state.position.x"};
    const auto results = batch.run(
        {{{}, json::parse(R"json({"setup": {"models": {"gravity": {"g": 3.7}}}})json")},
         {{}, json::parse(R"json({"setup": {"models": {"gravity": {"type": "wrong"}}}})json")}},
        options);
    CHECK(results[0].outputs[0] == doctest::Approx(100 * 100 * std::sin(1.4) / 3.7).epsilon(1e-9));
    CHECK(results[1].status.failed());
    CHECK(results[1].status.message.find("unknown model type") != std::string::npos);
}

TEST_CASE("Monte Carlo runs repeat exactly, and the draws follow their distributions") {
    const MonteCarloSpec spec = parse_monte_carlo(json::parse(R"json({
        "runs": 2000, "seed": 42,
        "dispersions": {
            "elevation": { "truncated_normal": { "mean": 0.7, "sd": 0.05, "min": 0.65, "max": 0.8 } },
            "speed": { "normal": { "mean": 100, "sd": 2 } },
            "unused": { "uniform": { "min": -1, "max": 3 } }
        },
        "outputs": ["state.position.x"]
    })json"));
    const auto a = monte_carlo_variants(spec);
    const auto b = monte_carlo_variants(spec);
    REQUIRE(a.size() == 2000);
    double mean_speed = 0.0, mean_unused = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        CHECK(a[i].start_values == b[i].start_values);
        // Dispersions in name order: elevation, speed, unused.
        const double el = a[i].start_values[0].second;
        CHECK(el >= 0.65);
        CHECK(el <= 0.8);
        mean_speed += a[i].start_values[1].second / 2000.0;
        mean_unused += a[i].start_values[2].second / 2000.0;
    }
    CHECK(std::abs(mean_speed - 100.0) < 4 * 2.0 / std::sqrt(2000.0));
    CHECK(std::abs(mean_unused - 1.0) < 4 * (4.0 / std::sqrt(12.0)) / std::sqrt(2000.0));
    // A single run can be repeated on its own.
    CHECK(sample_run(spec.dispersions, 42, 1234) == a[1234].start_values);
    CHECK_THROWS_WITH(
        (void)parse_monte_carlo(json::parse(R"json({"dispersions": {"x": {"gauss": {}}}})json")),
        doctest::Contains("unknown key 'gauss'"));
    CHECK_THROWS_WITH((void)parse_monte_carlo(json::parse(R"json({"runs": 2.5})json")),
                      doctest::Contains("whole number"));
    CHECK_THROWS_WITH((void)parse_monte_carlo(json::parse(
                          R"json({"dispersions": {"x": {"uniform": {"min": 2, "max": 1}}}})json")),
                      doctest::Contains("max must not be below min"));
    // A study is checked against the model before any run.
    const auto model = build_model(json::parse(ballistic));
    CHECK_THROWS_WITH(
        (void)check_monte_carlo(spec, *model),
        doctest::Contains("monte_carlo.dispersions.unused: unknown variable 'unused'"));
    MonteCarloSpec wrong_output =
        parse_monte_carlo(json::parse(R"json({"outputs": ["geo.altitud"]})json"));
    CHECK_THROWS_WITH((void)check_monte_carlo(wrong_output, *model),
                      doctest::Contains("Did you mean 'geo.altitude'"));
    MonteCarloSpec state = parse_monte_carlo(json::parse(
        R"json({"dispersions": {"state.velocity.x": {"normal": {"mean": 0, "sd": 1}}}})json"));
    CHECK_THROWS_WITH((void)check_monte_carlo(state, *model), doctest::Contains("setup.initial_state"));
    // Without the check, a batch reports a dispersed variable that does not exist, as a failed run.
    Batch batch(json::parse(ballistic));
    MonteCarloSpec small = spec;
    small.runs = 3;
    small.options.threads = 2;
    const auto results = batch.run(monte_carlo_variants(small), small.options);
    CHECK(results[0].status.failed());
    CHECK(results[0].status.message.find("unused") != std::string::npos);
}
