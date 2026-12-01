// Milestone 28: warnings about what is allowed but probably not meant, and the summary of a run
// that the command-line program prints and writes as JSON.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

using namespace flukt;

namespace {

/// A small rocket over a flat Earth, 2 m up; `start` adds to its initial state (after a comma),
/// `models` to its models and `record` replaces its recorders.
std::string rocket(const std::string& start, const std::string& models = "",
                   const std::string& record = R"("record": { "flight": {
                       "variables": ["time", "geo.altitude", "vehicle.mass", "thrust.magnitude"],
                       "every": 0.5 } },)") {
    return R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 2 } } )" +
           start + R"( },
            "vehicle": { "mass": { "initial": 25, "rate": "-thrust.mass_flow" },
                         "reference_area": 0.0177 },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "us1976" },
                "thrust": { "type": "thrust", "specific_impulse": 230,
                            "reference_force": { "table": { "axes": [[0, 2.9, 3]],
                                                            "values": [600, 600, 0] },
                                                 "inputs": ["phase.time"],
                                                 "out_of_range": "clamp" } },
                "drag": { "type": "drag_only", "cd": 0.45 } )" +
           models + R"(
            },
            )" + record +
           R"(
            "stop": "geo.altitude < 0"
        }
    })";
}

const char* launch =
    R"(, "velocity": { "launch": { "speed": 30, "azimuth": 0, "elevation": 1.4 } })";

/// Replaces the first `what` in `text`.
std::string replaced(std::string text, const std::string& what, const std::string& with) {
    const std::size_t at = text.find(what);
    REQUIRE(at != std::string::npos);
    return text.replace(at, what.size(), with);
}

std::vector<std::string> codes(const std::vector<Warning>& warnings) {
    std::vector<std::string> out;
    for (const Warning& w : warnings) {
        out.push_back(w.code);
    }
    return out;
}

} // namespace

TEST_CASE("a well-made flight has no warnings, and its summary says what it did") {
    Simulation sim = Simulation::from_text(rocket(launch));
    CHECK(sim.model().warnings.empty());
    REQUIRE(sim.run().finished());
    CHECK(run_warnings(sim).empty());

    const json s = run_summary(sim);
    CHECK(s.at("status") == "finished");
    CHECK(s.at("message") == "stop condition \"geo.altitude < 0\"");
    CHECK(s.at("start_time") == 0.0);
    CHECK(s.at("time").get<double>() == doctest::Approx(sim.time()));
    CHECK(s.at("phase") == "main");
    CHECK(s.at("events").back().at("text").get<std::string>().starts_with("end:"));
    CHECK(s.at("statistics").at("steps").get<long long>() == sim.statistics().steps);
    CHECK(s.at("end_values").at("vehicle.mass").at("unit") == "kg");
    CHECK(s.at("end_values").at("vehicle.mass").at("value").get<double>() ==
          doctest::Approx(sim.get("vehicle.mass")));
    CHECK(s.at("warnings").empty());

    const Recording& r = sim.results("flight");
    const json& alt = s.at("recorders").at("flight").at("columns").at("geo.altitude");
    CHECK(s.at("recorders").at("flight").at("rows") == r.rows());
    double highest = -1.0, at = 0.0;
    for (std::size_t i = 0; i < r.rows(); ++i) {
        if (r.column("geo.altitude")[i] > highest) {
            highest = r.column("geo.altitude")[i];
            at = r.column("time")[i];
        }
    }
    MESSAGE("apogee " << highest << " m at " << at << " s");
    CHECK(highest > 300.0);
    CHECK(alt.at("unit") == "m");
    CHECK(alt.at("first") == 2.0);
    CHECK(alt.at("max") == highest);
    CHECK(alt.at("max_time") == at);
    CHECK(std::abs(alt.at("last").get<double>()) < 1e-6);
    CHECK(alt.at("nan_count") == 0);
}

TEST_CASE("angles that look like degrees where radians are expected are warned of") {
    SUBCASE("in the initial state") {
        const Simulation sim = Simulation::from_text(
            rocket(R"(, "velocity": { "launch": { "speed": 30, "azimuth": 0, "elevation": 80 } })"));
        REQUIRE(sim.model().warnings.size() == 1);
        const Warning& w = sim.model().warnings.front();
        CHECK(w.code == "angle_in_degrees");
        CHECK(w.where == "setup.initial_state.velocity.launch.elevation");
        CHECK(w.message.find("{\"value\": 80, \"unit\": \"deg\"}") != std::string::npos);
    }
    SUBCASE("through a stored variable the initial state uses") {
        const std::string text = replaced(
            rocket(R"(, "velocity": { "launch": { "speed": 30, "azimuth": 0,
                                                  "elevation": "tilt" } })"),
            "\"initial_state\"", R"("variables": { "tilt": { "initial": 85 } }, "initial_state")");
        const Simulation sim = Simulation::from_text(text);
        CHECK(codes(sim.model().warnings) == std::vector<std::string>{"angle_in_degrees"});
    }
    SUBCASE("in a model's parameter, once however many phases define it") {
        std::string text = rocket(launch, R"(, "wind": { "type": "horizontal", "speed": 3,
                                                       "from_direction": 270 })");
        text.insert(text.rfind('}'),
                    R"(, "phases": [ { "name": "one", "until": "time >= 1" }, { "name": "two" } ])");
        const Simulation sim = Simulation::from_text(text);
        REQUIRE(sim.model().warnings.size() == 1);
        CHECK(sim.model().warnings.front().where == "phase 'one': models.wind.from_direction");
    }
    SUBCASE("not when the unit is given, or the angle is small, or computed") {
        for (const char* elevation : {R"({"value": 80, "unit": "deg"})", "1.4", "\"80 * pi / 180\"",
                                      R"({"value": 400, "unit": "deg"})"}) {
            CAPTURE(elevation);
            const Simulation sim = Simulation::from_text(rocket(
                std::string(R"(, "velocity": { "launch": { "speed": 30, "azimuth": 0, "elevation": )") +
                elevation + " } }"));
            CHECK(sim.model().warnings.empty());
        }
    }
}

TEST_CASE("a run that ends as it begins is warned of") {
    // A body at rest on the ground, without thrust: gravity takes it below at once.
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 25, "reference_area": 0.0177 },
            "models": { "gravity": { "type": "constant" }, "atmosphere": { "type": "us1976" },
                        "drag": { "type": "drag_only", "cd": 0.45 } },
            "record": { "flight": { "variables": ["time", "geo.altitude"], "every": 0.1 } },
            "stop": "geo.altitude < 0"
        }
    })");
    REQUIRE(sim.run().finished());
    const std::vector<Warning> w = run_warnings(sim);
    CHECK(codes(w) == std::vector<std::string>{"ended_at_start"});
    CHECK(w.front().message.find("geo.altitude < 0") != std::string::npos);
}

TEST_CASE("recorded values that never change are warned of, but not the configuration's own") {
    // A motor that never fires: no thrust, so the mass stays as it was.
    Simulation sim = Simulation::from_text(replaced(rocket(launch), "[600, 600, 0]", "[0, 0, 0]"));
    REQUIRE(sim.run().finished());
    const std::vector<Warning> w = run_warnings(sim);
    REQUIRE(codes(w) == std::vector<std::string>{"unchanged_values"});
    CHECK(w.front().where == "record.flight");
    CHECK(w.front().message.find("vehicle.mass (always 25 kg)") != std::string::npos);
    // A force that stays at zero may never be meant to act, as a tail skid's on a good landing.
    CHECK(w.front().message.find("thrust.magnitude") == std::string::npos);
    CHECK(w.front().message.find("geo.altitude") == std::string::npos);

    // A constant mass, defined by the configuration, is no surprise.
    Simulation sim2 = Simulation::from_text(
        replaced(rocket(launch), R"({ "initial": 25, "rate": "-thrust.mass_flow" })", "25"));
    REQUIRE(sim2.run().finished());
    CHECK(run_warnings(sim2).empty());
}

TEST_CASE("a configuration that records nothing is warned of") {
    Simulation sim = Simulation::from_text(rocket(launch, "", ""));
    CHECK(codes(run_warnings(sim)) == std::vector<std::string>{"nothing_recorded"});
    REQUIRE(sim.run().finished());
    CHECK(codes(run_warnings(sim)) == std::vector<std::string>{"nothing_recorded"});
    CHECK(run_summary(sim).at("recorders").empty());
}

TEST_CASE("a table's columns are summarised for studies") {
    ResultTable t;
    t.columns.push_back(ResultColumn{.name = "run", .kind = ResultColumn::Kind::integer,
                                     .numbers = {0, 1, 2, 3, 4}});
    t.columns.push_back(ResultColumn{.name = "range", .unit = "m",
                                     .numbers = {1, 2, 3, 4, std::nan("")}});
    t.columns.push_back(ResultColumn{.name = "nothing", .numbers = {std::nan("")}});
    const json s = table_summary(t);
    CHECK_FALSE(s.contains("run"));
    const json& range = s.at("range");
    CHECK(range.at("unit") == "m");
    CHECK(range.at("count") == 4);
    CHECK(range.at("mean") == 2.5);
    CHECK(range.at("sd").get<double>() == doctest::Approx(std::sqrt(5.0 / 3.0)));
    CHECK(range.at("min") == 1.0);
    CHECK(range.at("p5").get<double>() == doctest::Approx(1.15));
    CHECK(range.at("p50") == 2.5);
    CHECK(range.at("p95").get<double>() == doctest::Approx(3.85));
    CHECK(range.at("max") == 4.0);
    CHECK(s.at("nothing").at("count") == 0);
    CHECK(s.at("nothing").at("mean").is_null());
}

TEST_CASE("the suggestion of an error message can be read back") {
    try {
        (void)Simulation::from_text(R"({ "format_version": 1, "run": { "central_body": "flat_earth" },
            "setup": { "models": { "gravity": { "type": "constnt" } }, "stop": "time > 1" } })");
        FAIL("expected a configuration error");
    } catch (const ConfigError& e) {
        CHECK(suggestion_in(e.message()) == "constant");
    }
    CHECK(suggestion_in("unknown variable 'x'") == "");
    CHECK(suggestion_in("Did you mean 'x") == "");
}

#if FLUKT_WITH_ERFA && FLUKT_WITH_LUA
TEST_CASE("a group's summary has its members', and their warnings named by member") {
    Group g = Group::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/rendezvous/rendezvous.jsonc");
    const json s = group_summary(g);
    CHECK(s.at("status") == "running");
    CHECK(s.at("members").size() == g.member_names().size());
    for (const std::string& name : g.member_names()) {
        CHECK(s.at("members").at(name).at("status") == "running");
    }
    CHECK(s.at("warnings").empty());
}

TEST_CASE("the examples raise no warnings") {
    // The examples are meant as they are written, so a warning about one would be a false alarm.
    const std::string folder = std::string(FLUKT_SOURCE_DIR) + "/examples/";
    // monte_carlo_rocket.jsonc is made for "flukt monte-carlo", whose table is its record; a run
    // of its own keeps nothing, as its warning says.
    {
        Simulation sim = Simulation::from_file(folder + "monte_carlo_rocket.jsonc");
        sim.run();
        CHECK(codes(run_warnings(sim)) == std::vector<std::string>{"nothing_recorded"});
    }
    for (const std::string name :
         {"airship.jsonc", "camera_drone.jsonc", "controlled_rocket.jsonc", "cubesat_detumble.jsonc",
          "earth_orientation.jsonc", "f16.jsonc", "f16_circle.jsonc", "f16_landing.jsonc",
          "f16_turbulence.jsonc", "five_phase_rocket.jsonc", "flat_earth_rocket.jsonc",
          "launch_to_orbit.jsonc", "light_aircraft.jsonc", "lua_recovery.jsonc",
          "lunar_orbit.jsonc", "mars_entry.jsonc",
          "rocket_sensors.jsonc", "round_earth_rocket.jsonc", "satellite_decay.jsonc",
          "satellite_orbit.jsonc", "six_dof_rocket.jsonc", "weather_balloon.jsonc"}) {
        CAPTURE(name);
        Simulation sim = Simulation::from_file(folder + name);
        sim.run();
        CHECK(to_json(run_warnings(sim)).dump(2) == "[]");
    }
    for (const std::string name : {"airport_radar.jsonc", "camera_drone_group.jsonc", "chase/chase.jsonc",
                             "rendezvous/radar_approach.jsonc", "rendezvous/rendezvous.jsonc",
                             "stages/stages.jsonc"}) {
        CAPTURE(name);
        Group g = Group::from_file(folder + name);
        g.run();
        CHECK(group_summary(g).at("warnings").dump(2) == "[]");
    }
}
#endif

TEST_CASE("the configurations of the guide to writing configurations set up and fly well") {
    // docs/writing_configurations.md, which `flukt guide` prints: every complete configuration
    // in it must set up, run to its end and raise no warning.
    std::ifstream in(std::string(FLUKT_SOURCE_DIR) + "/docs/writing_configurations.md",
                     std::ios::binary);
    REQUIRE(in.good());
    std::stringstream text;
    text << in.rdbuf();
    const std::string page = text.str();
    int found = 0;
    for (std::size_t at = page.find("```jsonc\n"); at != std::string::npos;
         at = page.find("```jsonc\n", at + 1)) {
        const std::size_t start = at + 9;
        const std::size_t end = page.find("```", start);
        REQUIRE(end != std::string::npos);
        const std::string block = page.substr(start, end - start);
        if (block.find("\"format_version\"") == std::string::npos) {
            continue;
        }
        ++found;
        CAPTURE(block);
        Simulation sim = Simulation::from_text(block, std::string(FLUKT_SOURCE_DIR) + "/examples");
        REQUIRE(sim.run().finished());
        CHECK(to_json(run_warnings(sim)).dump() == "[]");
        double highest = 0.0;
        for (double h : sim.results("flight").column("geo.altitude")) {
            highest = std::max(highest, h);
        }
        MESSAGE("the guide's rocket reaches " << highest << " m");
        CHECK(highest > 300.0);
    }
    CHECK(found == 1);
}
