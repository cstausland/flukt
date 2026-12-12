// Milestone 4: rails, holding, one-time assignments, events, jumps between phases and include
// files.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double g0 = 9.80665;

std::vector<LogEntry> entries(const Simulation& sim, const std::string& part) {
    std::vector<LogEntry> out;
    for (const LogEntry& e : sim.events()) {
        if (e.text.find(part) != std::string::npos) {
            out.push_back(e);
        }
    }
    return out;
}

/// Files kept in memory, to test includes without touching the disk.
class MemoryFiles final : public FileProvider {
public:
    std::map<std::string, std::string> files;
    std::string read(const std::string& path, const std::string& base_dir) const override {
        const std::string full = resolve_path(path, base_dir);
        const auto it = files.find(full);
        if (it == files.end()) {
            throw Error("no file '" + full + "'");
        }
        return it->second;
    }
};

} // namespace

TEST_CASE("a rocket on a rail leaves it at the speed of constant acceleration along the rail") {
    const double el = 1.2, length = 10.0, a = 2000.0 / 50.0 - g0 * std::sin(el);
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "attitude": { "launch": { "azimuth": 0.3, "elevation": 1.2 } } },
            "vehicle": { "mass": 50 },
            "models": { "gravity": { "type": "constant" },
                        "thrust": { "type": "thrust", "reference_force": 2000 } },
            "record": { "track": { "variables": ["state.position"], "every": "step" } }
        },
        "phases": [
            { "name": "rail", "motion": "rail", "until": "launch.slant_range >= 10" },
            { "name": "free", "motion": { "type": "3dof", "attitude": "inertial_velocity" },
              "until": "phase.time >= 0.5" }
        ]
    })");
    REQUIRE(sim.run().finished());
    const auto ends = entries(sim, "phase 'rail' ended");
    REQUIRE(ends.size() == 1);
    CHECK(ends[0].time == doctest::Approx(std::sqrt(2 * length / a)).epsilon(1e-10));
    // Every recorded position on the rail lies on the line through the start.
    const Recording& r = sim.results("track");
    for (std::size_t i = 0; i < r.rows(); ++i) {
        const double x = r.data[0][i], y = r.data[1][i], z = r.data[2][i];
        if (std::hypot(x, y, z) > 10.0 + 1e-9) {
            break; // past the rail
        }
        CHECK(std::abs(y - x * std::tan(0.3)) < 1e-9);
        CHECK(std::abs(-z - std::hypot(x, y) * std::tan(el)) < 1e-9);
    }
}

TEST_CASE("held on the pad until the thrust exceeds the weight; no sliding back on the rail") {
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "attitude": { "launch": { "azimuth": 0, "elevation": 1.3 } } },
            "vehicle": { "mass": 50 },
            "models": { "gravity": { "type": "constant" },
                        "thrust": { "type": "thrust",
                                    "reference_force": { "table": { "axes": [[0, 2, 100]], "values": [0, 1000, 1000] },
                                                         "inputs": ["time"] } } }
        },
        "phases": [
            { "name": "pad", "motion": "held", "until": "time >= 0.5" },
            { "name": "rail", "motion": "rail", "until": "launch.slant_range >= 5" }
        ]
    })");
    sim.advance_to(0.5);
    CHECK(sim.phase() == "rail");
    CHECK(sim.get("geo.speed") == 0.0);
    // Thrust (250 N at 0.5 s) is below the weight component along the rail (478 N): no motion.
    sim.advance_to(0.9);
    CHECK(sim.get("launch.slant_range") == 0.0);
    // The body starts moving when thrust exceeds m g sin(elevation), at t = 2 * 478.0 / 1000.
    REQUIRE(sim.run().finished());
    const double t_move = 2.0 * 50 * g0 * std::sin(1.3) / 1000.0;
    CHECK(sim.time() > t_move);
}

TEST_CASE("held over the rotating Earth, the vehicle turns with the ground") {
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_inertial" },
        "setup": {
            "initial_state": { "position": { "geodetic": { "latitude": 0.8, "longitude": 0.1, "altitude": 0 } } },
            "models": { "gravity": { "type": "j2" } },
            "motion": "held"
        }
    })");
    const std::vector<double> start = sim.get_values("geo.position_fixed");
    sim.advance_to(3600.0);
    const std::vector<double> now = sim.get_values("geo.position_fixed");
    // Only integration error remains: positions of 6400 km at a relative tolerance of 1e-8.
    CHECK(std::hypot(now[0] - start[0], now[1] - start[1], now[2] - start[2]) < 1e-2);
    CHECK(std::abs(sim.get("geo.altitude")) < 1e-2);
    CHECK(sim.get("geo.speed") < 1e-9);
}

TEST_CASE("at_start assignments jump stored values, and both sides are recorded") {
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "variables": { "stage": { "initial": 1 } },
            "vehicle": { "mass": { "initial": 100 } },
            "record": { "track": { "variables": ["time", "vehicle.mass", "stage"] } }
        },
        "phases": [
            { "name": "first", "until": "time >= 1" },
            { "name": "second", "at_start": { "vehicle.mass": "vehicle.mass - 12", "stage": "stage + 1" },
              "until": "time >= 2" }
        ]
    })");
    REQUIRE(sim.run().finished());
    CHECK(sim.get("vehicle.mass") == 88.0);
    CHECK(sim.get("stage") == 2.0);
    const Recording& r = sim.results("track");
    std::vector<double> at_one;
    for (std::size_t i = 0; i < r.rows(); ++i) {
        if (r.data[0][i] == 1.0) {
            at_one.push_back(r.data[1][i]);
        }
    }
    CHECK(at_one == std::vector<double>{100.0, 88.0});
}

TEST_CASE("events are located precisely and their assignments act at that moment") {
    const double v = 50.0, el = 0.9;
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "launch": { "speed": 50, "azimuth": 0, "elevation": 0.9 } } },
            "variables": { "apogee_height": { "initial": 0 }, "kicks": { "initial": 0 } },
            "models": { "gravity": { "type": "constant" } },
            "events": {
                "apogee": { "when": "state.velocity.z >= 0", "set": { "apogee_height": "geo.altitude" } },
                "kick": { "when": "time >= 1", "set": { "state.velocity.y": "state.velocity.y + 10", "kicks": "kicks + 1" } }
            },
            "stop": "geo.altitude < 0"
        }
    })");
    REQUIRE(sim.run().finished());
    const double vz = v * std::sin(el);
    CHECK(sim.get("apogee_height") == doctest::Approx(vz * vz / (2 * g0)).epsilon(1e-10));
    const auto apogee = entries(sim, "event 'apogee'");
    REQUIRE(apogee.size() == 1);
    CHECK(apogee[0].time == doctest::Approx(vz / g0).epsilon(1e-10));
    CHECK(sim.get("kicks") == 1.0);
    // The sideways kick at t = 1 moves the impact point 10 * (T - 1) metres east.
    const double flight = 2 * vz / g0;
    CHECK(sim.get("state.position.y") == doctest::Approx(10 * (flight - 1)).epsilon(1e-9));
}

TEST_CASE("two phases that jump to each other run until the stop condition") {
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": { "stop": "time >= 10" },
        "phases": [
            { "name": "a", "until": { "when": "phase.time >= 1", "next": "b" } },
            { "name": "b", "until": { "when": "phase.time >= 2", "next": "a" } },
            { "name": "never", "based_on": "setup" }
        ]
    })");
    REQUIRE(sim.run().finished());
    std::vector<double> starts_of_a, starts_of_b;
    for (const LogEntry& e : sim.events()) {
        if (e.text == "phase 'a' started") {
            starts_of_a.push_back(e.time);
        }
        if (e.text == "phase 'b' started") {
            starts_of_b.push_back(e.time);
        }
        CHECK(e.text.find("'never'") == std::string::npos);
    }
    CHECK(starts_of_a == std::vector<double>{0, 3, 6, 9});
    CHECK(starts_of_b == std::vector<double>{1, 4, 7});
    CHECK(sim.time() == 10.0);
}

TEST_CASE("the five-phase example runs through its phases in order") {
    Simulation sim =
        Simulation::from_file(std::string(FLUKT_SOURCE_DIR) + "/examples/five_phase_rocket.jsonc");
    REQUIRE(sim.run().finished());
    std::vector<std::string> order;
    double boost_end = 0, coast_end = 0, second_end = 0;
    for (const LogEntry& e : sim.events()) {
        if (e.text.find("started") != std::string::npos) {
            order.push_back(e.phase);
        }
        if (e.text.find("phase 'boost' ended") != std::string::npos) {
            boost_end = e.time;
        }
        if (e.text.find("phase 'coast' ended") != std::string::npos) {
            coast_end = e.time;
        }
        if (e.text.find("phase 'second_boost' ended") != std::string::npos) {
            second_end = e.time;
        }
    }
    CHECK(order == std::vector<std::string>{"rail", "boost", "coast", "second_boost", "descent"});
    CHECK(coast_end == 12.0);
    CHECK(second_end == doctest::Approx(15.6).epsilon(1e-12));
    CHECK(boost_end == doctest::Approx(3.6).epsilon(1e-12));
    CHECK(entries(sim, "event 'apogee'").size() == 1);
    CHECK(sim.phase() == "descent");
    // Two burns of 6905 N s each at a specific impulse of 230 s, and the 3 kg motor dropped.
    // The motor table runs on burn_time, not on time itself, so the integrator cannot stop
    // at its corners (a simplification, see docs/simplifications.md). The mass is then only
    // accurate to some 1e-7 to 1e-6, depending on where the steps fall, which differs between
    // platforms.
    const double expected = 40 - 3 - 2 * 6905 / (230 * g0);
    const double relative = std::abs(sim.get("vehicle.mass") - expected) / expected;
    MESSAGE("five-phase example: relative error of the burnt-out mass " << relative);
    CHECK(relative < 1e-5);
}

TEST_CASE("include files are merged, with table paths relative to the included file") {
    auto files = std::make_shared<MemoryFiles>();
    files->files["cfg/main.jsonc"] = R"({
        // the main file
        "format_version": 1,
        "include": ["parts/vehicle.jsonc", "parts/site.jsonc"],
        "setup": { "vehicle": { "mass": 20 }, "stop": "time >= 1" }
    })";
    files->files["cfg/parts/vehicle.jsonc"] = R"({
        "format_version": 1,
        "include": "common.jsonc",
        "setup": {
            "vehicle": { "mass": 10, "reference_area": 0.01 },
            "models": { "drag": { "type": "drag_only",
                                  "cd": { "table": "tables/cd.csv", "inputs": ["aero.mach"], "out_of_range": "clamp" } } }
        }
    })";
    files->files["cfg/parts/common.jsonc"] = R"({
        "format_version": 1,
        "setup": { "models": { "atmosphere": { "type": "us1976" }, "gravity": { "type": "constant" } } }
    })";
    files->files["cfg/parts/tables/cd.csv"] = "0,0.4\n2,0.5\n";
    files->files["cfg/parts/site.jsonc"] = R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": { "initial_state": { "position": { "local": { "altitude": 1000 } } } }
    })";
    SetupOptions options;
    options.files = files;
    Simulation sim = Simulation::from_file("cfg/main.jsonc", options);
    REQUIRE(sim.run().finished());
    CHECK(sim.get("vehicle.mass") == 20.0); // the including file wins
    CHECK(sim.get("drag.cd") == doctest::Approx(0.4).epsilon(0.01));
    const json resolved = sim.resolved_config();
    CHECK(resolved.at("included_files").size() == 3);
    CHECK_FALSE(resolved.contains("include"));

    files->files["cfg/a.jsonc"] = R"({"format_version": 1, "include": "b.jsonc"})";
    files->files["cfg/b.jsonc"] = R"({"format_version": 1, "include": "a.jsonc"})";
    CHECK_THROWS_WITH((void)Simulation::from_file("cfg/a.jsonc", options),
                      doctest::Contains("in a circle"));
    files->files["cfg/c.jsonc"] = R"({"format_version": 1, "include": "d.jsonc"})";
    files->files["cfg/d.jsonc"] = R"({"format_version": 2})";
    CHECK_THROWS_WITH((void)Simulation::from_file("cfg/c.jsonc", options),
                      doctest::Contains("same \"format_version\""));
    files->files["cfg/e.jsonc"] = R"({"format_version": 1, "include": "missing.jsonc"})";
    CHECK_THROWS_WITH((void)Simulation::from_file("cfg/e.jsonc", options),
                      doctest::Contains("missing.jsonc"));
}

TEST_CASE("null means not there, also where there is nothing to remove") {
    // In setup, in a section a phase adds whole, and in a phase that replaces a setting.
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 1000 } } },
            "vehicle": { "mass": 10, "reference_area": 0.01 },
            "models": { "gravity": { "type": "constant" }, "drag": null },
            "record": null,
            "events": null,
            "stop": "time >= 2"
        },
        "phases": [
            { "name": "a", "until": "time >= 1",
              "record": { "track": { "variables": ["time", "geo.altitude"], "every": 0.5,
                                     "file": null } } },
            { "name": "b", "motion": { "type": "3dof", "attitude": null } }
        ]
    })");
    REQUIRE(sim.run().finished());
    CHECK(sim.recorder_names() == std::vector<std::string>{"track"});
    CHECK(sim.get("geo.altitude") == doctest::Approx(1000 - 0.5 * g0 * 4).epsilon(1e-9));
}

TEST_CASE("mistakes in phases and events give clear messages") {
    auto fails = [](const std::string& text, const std::string& part) {
        CAPTURE(part);
        try {
            (void)Simulation::from_text(text);
            FAIL("expected an error");
        } catch (const ConfigError& e) {
            const std::string what = e.what();
            CHECK(what.find(part) != std::string::npos);
            if (what.find(part) == std::string::npos) {
                MESSAGE(what);
            }
        }
    };
    const std::string head = R"({"format_version": 1, "run": {"central_body": "flat_earth"}, )";
    fails(
        head +
            R"("setup": {"variables": {"k": 2}}, "phases": [{"name": "a", "at_start": {"k": 3}}]})",
        "'k' is defined, so a one-time assignment would be overwritten at once");
    fails(head + R"("phases": [{"name": "a", "at_start": {"geo.altitude": 3}}]})",
          "is computed by a model and cannot be assigned");
    fails(head + R"("phases": [{"name": "a", "at_start": {"time": 3}}]})",
          "the time cannot be assigned");
    fails(head + R"("setup": {"events": {"e": {"set": {}}}}})", "an event needs \"when\"");
    fails(head + R"("setup": {"events": {"e": {"when": "time > 1", "sett": {}}}}})",
          "Did you mean 'set'?");
    fails(head + R"("setup": {"motion": {"type": "rail", "attitude": "launch"}}})",
          "\"attitude\" cannot be set");
    fails(head + R"("setup": {"motion": "rial"}})", "Did you mean 'rail'?");
    fails(head + R"("setup": {"variables": {"v": {"initial": [0, 0, 0]}}},
                    "phases": [{"name": "a", "at_start": {"v": 1}}]})",
          "give a list of 3");
}

TEST_CASE("an event can stop the run, after its assignments, with its message") {
    const char* text = R"({
        "format_version": 1,
        "kind": "configuration",
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "launch": { "speed": 50, "azimuth": 0, "elevation": 0.9 } } },
            "variables": { "apogee_height": { "initial": 0 } },
            "models": { "gravity": { "type": "constant" } },
            "events": {
                "apogee": { "when": "state.velocity.z >= 0", "set": { "apogee_height": "geo.altitude" },
                            "stop": true, "message": "apogee reached" }
            },
            "stop": "geo.altitude < 0"
        }
    })";
    Simulation sim = Simulation::from_text(text);
    REQUIRE(sim.run().finished());
    const double vz = 50 * std::sin(0.9);
    CHECK(sim.time() == doctest::Approx(vz / g0).epsilon(1e-10));
    CHECK(sim.status().message == "apogee reached");
    CHECK(sim.get("apogee_height") == doctest::Approx(vz * vz / (2 * g0)).epsilon(1e-10));
    CHECK(entries(sim, "end: apogee reached").size() == 1);
    // Without a message, the log names the event and its condition.
    json c = parse_json(text, "configuration");
    c["setup"]["events"]["apogee"].erase("message");
    sim = Simulation::from_config(c);
    REQUIRE(sim.run().finished());
    CHECK(sim.status().message == "event 'apogee': \"state.velocity.z >= 0\"");
    // "stop": false is an event as any other.
    c["setup"]["events"]["apogee"]["stop"] = false;
    sim = Simulation::from_config(c);
    REQUIRE(sim.run().finished());
    CHECK(sim.get("geo.altitude") == doctest::Approx(0.0).epsilon(1e-6));
    c["setup"]["events"]["apogee"]["stop"] = "yes";
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("true or false"),
                         ConfigError);
}

TEST_CASE("a configuration may say \"kind\": \"configuration\", and only that") {
    json c = parse_json(R"({"format_version": 1, "kind": "configuration",
        "run": {"central_body": "flat_earth"}, "setup": {"stop": "time > 1"}})",
                        "c");
    CHECK_NOTHROW((void)Simulation::from_config(c));
    c["kind"] = "group";
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("group file"),
                         ConfigError);
    c["kind"] = "configurations";
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c),
                         doctest::Contains("expected \"configuration\""), ConfigError);
}

TEST_CASE("names renamed in 0.4.0 are answered with their new names") {
    json c = parse_json(R"({"format_version": 1, "run": {"central_body": "earth"},
        "setup": {"initial_state": {"position": {"geodetic": {"latitude": 0, "longitude": 0, "altitude": 100}}},
                  "models": {"atmosphere": {"type": "us1976"},
                             "lift": {"type": "buoyancy", "volume": 1, "center": [0, 0, 0]}},
                  "stop": "time > 1"}})",
                        "c");
    CHECK_THROWS_WITH_AS(
        (void)Simulation::from_config(c),
        doctest::Contains("Did you mean 'center_of_buoyancy'? It is called so since "
                          "Flukt 0.4.0."),
        ConfigError);
    c["setup"]["models"]["lift"].erase("center");
    c["setup"]["models"]["turbulence"] = {{"type", "turbulence"}, {"wind_from", 0}};
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c),
                         doctest::Contains("Did you mean 'from_direction'?"), ConfigError);
    // A typo is still a typo.
    c["setup"]["models"]["turbulence"] = {{"type", "turbulence"}, {"from_directon", 0}};
    try {
        (void)Simulation::from_config(c);
        FAIL("accepted");
    } catch (const ConfigError& e) {
        CHECK(suggestion_in(e.message()) == "from_direction");
        CHECK(std::string(e.what()).find("0.4.0") == std::string::npos);
    }
}

TEST_CASE("names in the reserved groups, also magnetic and flukt, are refused") {
    for (const char* name : {"geo.x", "magnetic.x", "flukt.x", "flukt"}) {
        CAPTURE(name);
        json c = parse_json(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
            "setup": {"stop": "time > 1"}})",
                            "c");
        c["setup"]["variables"][name] = 1.0;
        CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("reserved"),
                             ConfigError);
    }
    json c = parse_json(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
        "setup": {"stop": "time > 1", "variables": {"sun.x": 1, "range.max": 2}}})",
                        "c");
    CHECK_NOTHROW((void)Simulation::from_config(c));
    CHECK(std::find(reserved_name_groups().begin(), reserved_name_groups().end(), "magnetic") !=
          reserved_name_groups().end());
}
