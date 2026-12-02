// Milestone 7: Lua definitions, actions, the sandbox and errors.

#include <flukt/flukt.hpp>
#include <flukt/sim/config.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace flukt;

namespace {

[[maybe_unused]] constexpr double g0 = 9.80665;

/// Files kept in memory, to test scripts without touching the disk.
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

/// A flight without air over a flat Earth, with extra parts merged in.
json ballistic(const char* extra = "{}") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "launch": { "speed": 100, "azimuth": 0, "elevation": 0.7 } } },
            "models": { "gravity": { "type": "constant" } },
            "stop": "geo.altitude < 0"
        }
    })json");
    return merge_settings(c, json::parse(extra));
}

} // namespace

#ifdef FLUKT_WITH_LUA

TEST_CASE("Lua functions define variables from their inputs") {
    Simulation sim = Simulation::from_config(ballistic(R"json({
        "run": { "lua": { "scripts": { "helpers": { "code": [
            "function twice(x) return 2 * x end",
            "aero = {}",
            "function aero.speed(vx, vy, vz) return math.sqrt(vx * vx + vy * vy + vz * vz) end",
            "function aero.climbing(vz) return vz < 0 end"
        ] } } } },
        "setup": { "variables": {
            "t2": { "lua": "twice", "inputs": ["time"] },
            "speed": { "lua": "aero.speed", "inputs": ["state.velocity"] },
            "climbing": { "lua": "aero.climbing", "inputs": "state.velocity.z" },
            "inline": { "lua": "function(t, h) return t + h end", "inputs": ["time", "geo.altitude"] },
            "constant": { "lua": "function() return 42 end" }
        } }
    })json"));
    sim.advance_to(3.0);
    CHECK(sim.get("t2") == 6.0);
    CHECK(sim.get("speed") == doctest::Approx(sim.get("geo.speed")).epsilon(1e-15));
    CHECK(sim.get("climbing") == 1.0);
    CHECK(sim.get("inline") == doctest::Approx(3.0 + sim.get("geo.altitude")).epsilon(1e-15));
    CHECK(sim.get("constant") == 42.0);
    sim.run();
    CHECK(sim.get("climbing") == 0.0);
}

TEST_CASE("a Lua definition gives the same flight as the same formula in an expression") {
    auto flight = [](const char* force) {
        json c = ballistic(R"json({"setup": {"vehicle": {"mass": 2},
                                    "models": {"push": {"type": "force", "frame": "ned"}}}})json");
        c["setup"]["models"]["push"]["components"] = json::array({json::parse(force), 0.0, 0.0});
        Simulation sim = Simulation::from_config(c);
        sim.run();
        return std::vector<double>{sim.time(), sim.get("state.position.x"),
                                   sim.get("state.velocity.x")};
    };
    const auto expression = flight(R"json("-0.01 * state.velocity.x * abs(state.velocity.x)")json");
    const auto lua = flight(R"json({"lua": "function(v) return -0.01 * v * math.abs(v) end",
                                    "inputs": ["state.velocity.x"]})json");
    CHECK(expression == lua);
}

TEST_CASE("a phase ends where a Lua value crosses its threshold, located precisely") {
    Simulation sim = Simulation::from_config(ballistic(R"json({
        "setup": { "variables": {
            "late": { "lua": "function(t) return t >= 2.5 end", "inputs": ["time"] },
            "above": { "lua": "function(h) return h - 50 end", "inputs": ["geo.altitude"] }
        } },
        "phases": [
            { "name": "first", "until": "late > 0.5" },
            { "name": "second", "until": { "when": "above <= 0", "next": "end" } }
        ]
    })json"));
    sim.run();
    double first_end = 0.0;
    for (const LogEntry& e : sim.events()) {
        if (e.text.find("phase 'first' ended") != std::string::npos) {
            first_end = e.time;
        }
    }
    CHECK(first_end == doctest::Approx(2.5).epsilon(1e-11));
    CHECK(sim.get("geo.altitude") == doctest::Approx(50.0).epsilon(1e-9));
}

TEST_CASE("Lua actions read and assign variables, log and stop") {
    Simulation sim = Simulation::from_config(ballistic(R"json({
        "run": { "lua": { "scripts": { "flight": { "code": [
            "local altitude = flukt.variable('geo.altitude')",
            "local apogee = flukt.variable('apogee')",
            "function on_apogee()",
            "  flukt.set(apogee, flukt.get(altitude))",
            "  flukt.log('apogee in phase ' .. flukt.phase() .. ' at ' .. string.format('%.3f', flukt.time()))",
            "end",
            "function count() flukt.set('steps', flukt.get('steps') + 1) end",
            "function started() flukt.set('started_at', flukt.time()) end",
            "function ended() flukt.set('ended_at', flukt.time()) end",
            "function low() if flukt.get(altitude) < 20 and flukt.get('state.velocity.z') > 0 then flukt.stop('low and falling') end end"
        ] } } } },
        "setup": {
            "variables": { "apogee": { "initial": 0 }, "steps": { "initial": 0 },
                           "started_at": { "initial": -1 }, "ended_at": { "initial": -1 } },
            "events": { "apogee": { "when": "state.velocity.z >= 0", "lua": "on_apogee" } },
            "lua_after_step": "count",
            "integrator": { "max_step": 0.1 }
        },
        "phases": [
            { "name": "up", "lua_at_end": "ended", "until": "time >= 3" },
            { "name": "on", "lua_at_start": "started", "lua_after_step": "low" }
        ]
    })json"));
    sim.advance_to(3.0);
    // The callback runs after any phase change the step caused, with the setting of the phase
    // then current: the step that ended phase 'up' ran the callback of phase 'on'.
    CHECK(sim.get("steps") == static_cast<double>(sim.statistics().steps - 1));
    CHECK(sim.get("ended_at") == 3.0);
    CHECK(sim.get("started_at") == 3.0);
    sim.run();
    const double vz = 100 * std::sin(0.7);
    CHECK(sim.get("apogee") == doctest::Approx(vz * vz / (2 * g0)).epsilon(1e-9));
    CHECK(sim.status().message == "low and falling");
    CHECK(sim.get("geo.altitude") < 20.0);
    CHECK(sim.get("geo.altitude") > 0.0);
    bool logged = false;
    for (const LogEntry& e : sim.events()) {
        if (e.text.starts_with("apogee in phase on at ")) {
            logged = true;
            CHECK(e.time == doctest::Approx(vz / g0).epsilon(1e-9));
        }
    }
    CHECK(logged);
    // The step counter stopped when the phase replaced the callback.
    CHECK(sim.get("steps") < static_cast<double>(sim.statistics().steps));
}

TEST_CASE("an action that changes the state restarts the integration from there") {
    Simulation sim = Simulation::from_config(ballistic(R"json({
        "setup": { "initial_state": { "position": { "local": { "altitude": 1000 } },
                                      "velocity": { "launch": null, "ned": [0, 0, 0] } },
                   "stop": "time >= 10" },
        "phases": [
            { "name": "fall", "until": "time >= 2" },
            { "name": "kick", "lua_at_start": "function() flukt.set('state.velocity', 10, 0, 0) end" }
        ]
    })json"));
    sim.run();
    CHECK(sim.get("state.position.x") == doctest::Approx(80.0).epsilon(1e-12));
    CHECK(sim.get("state.velocity.z") == doctest::Approx(g0 * 8).epsilon(1e-12));
}

TEST_CASE("definitions cannot read or assign other variables, and actions only stored ones") {
    Simulation reads = Simulation::from_config(ballistic(R"json({
        "setup": { "variables": { "x": { "lua": "function(t) return flukt.get('time') end", "inputs": ["time"] } } }
    })json"));
    reads.advance_to(1.0);
    CHECK(reads.status().failed());
    CHECK(reads.status().message.find("flukt.get is not available in a definition") !=
          std::string::npos);
    CHECK(reads.status().message.find("the Lua function at phase 'main': variables.x.lua failed") !=
          std::string::npos);

    Simulation assigns = Simulation::from_config(ballistic(R"json({
        "setup": { "variables": { "d": "2 * time" },
                   "events": { "e": { "when": "time >= 1", "lua": "function() flukt.set('d', 3) end" } } }
    })json"));
    assigns.run();
    CHECK(assigns.status().failed());
    CHECK(assigns.status().message.find("'d' is defined and cannot be assigned") !=
          std::string::npos);
}

TEST_CASE("Lua mistakes are reported with their place") {
    auto files = std::make_shared<MemoryFiles>();
    files->files["cfg/bad.lua"] = "function f(x)\n  return x +\nend\n";
    files->files["cfg/fails.lua"] = "local t = nil\nlocal y = t.field\n";
    files->files["cfg/ok.lua"] = "limit = 3\nfunction f(x) return x end\n";
    SetupOptions options;
    options.files = files;
    auto setup = [&](const char* extra) {
        return build_model(ballistic(extra), "cfg", options);
    };
    CHECK_THROWS_WITH(
        (void)setup(R"json({"run": {"lua": {"scripts": {"bad": "bad.lua"}}}})json"),
        doctest::Contains("run.lua.scripts.bad: bad.lua:3: unexpected symbol near 'end'"));
    CHECK_THROWS_WITH(
        (void)setup(R"json({"run": {"lua": {"scripts": {"fails": "fails.lua"}}}})json"),
        doctest::Contains("failed while loading: fails.lua:2: attempt to index a nil value"));
    CHECK_THROWS_WITH((void)setup(R"json({"run": {"lua": {"scripts": {"missing": "missing.lua"}}}})json"),
                      doctest::Contains("run.lua.scripts.missing: no file 'cfg/missing.lua'"));
    CHECK_THROWS_WITH((void)setup(R"json({"run": {"lua": {"scripts": {"ok": "ok.lua"}}},
                                    "setup": {"variables": {"v": {"lua": "g", "inputs": ["time"]}}}})json"),
                      doctest::Contains("the Lua scripts define no function 'g'"));
    CHECK_THROWS_WITH((void)setup(R"json({"run": {"lua": {"scripts": {"ok": "ok.lua"}}},
                                    "setup": {"variables": {"v": {"lua": "limit", "inputs": ["time"]}}}})json"),
                      doctest::Contains("'limit' is a number in Lua, not a function"));
    CHECK_THROWS_WITH(
        (void)setup(R"json({"setup": {"variables": {"v": {"lua": "function(x) return x + end"}}}})json"),
        doctest::Contains("phase 'main': variables.v.lua: inline:1: unexpected symbol near 'end'"));
    CHECK_THROWS_WITH((void)setup(R"json({"setup": {"variables": {"v": {"lua": "3 + 4"}}}})json"),
                      doctest::Contains("expected the name of a Lua function"));
    CHECK_THROWS_WITH((void)setup(R"json({"run": {"lua": {"libraries": ["oss"]}}})json"),
                      doctest::Contains("Did you mean 'os'"));
    CHECK_THROWS_WITH(
        (void)setup(
            R"json({"setup": {"variables": {"v": {"lua": "f", "inputs": ["geo.altitud"]}}}})json"),
        doctest::Contains("Did you mean 'geo.altitude'"));

    // Errors while running end the run with Lua's message: at once for a value the flight needs
    // (here for an event), at the end of the call for a value nothing needs.
    Simulation runtime = Simulation(setup(R"json({"setup": {
        "variables": {"v": {"lua": "function(t) if t > 1 then error('too late') end return t end", "inputs": ["time"]}},
        "events": {"e": {"when": "v > 100"}}}})json"));
    runtime.run();
    CHECK(runtime.status().failed());
    CHECK(runtime.status().message.find("the Lua function at phase 'main': variables.v.lua failed: "
                                        "inline:1: too late") != std::string::npos);
    CHECK(runtime.time() > 1.0); // at the end of the step in which it happened
    CHECK(runtime.time() < 5.0);
    Simulation unused = Simulation(setup(R"json({"setup": {
        "variables": {"v": {"lua": "function(t) if t > 1 then error('too late') end return t end", "inputs": ["time"]}}}})json"));
    unused.run();
    CHECK(unused.status().failed());
    CHECK(unused.status().message.find("too late") != std::string::npos);
    Simulation type = Simulation(setup(R"json({"setup": {"variables": {
        "v": {"lua": "function(t) return 'fast' end", "inputs": ["time"]}}}})json"));
    type.advance_to(0.5);
    CHECK(type.status().message.find("returned a string instead of a number") != std::string::npos);
}

TEST_CASE("the sandbox keeps files and the system out unless they are asked for") {
    const char* probe = R"json({"setup": {"variables": {"closed": {"lua":
        "function() return io == nil and os == nil and package == nil and debug == nil and dofile == nil and loadfile == nil end"}}}})json";
    Simulation closed = Simulation::from_config(ballistic(probe));
    CHECK(closed.get("closed") == 1.0);
    json open = ballistic(probe);
    open["run"]["lua"]["libraries"] = {"io", "os"};
    CHECK(Simulation::from_config(open).get("closed") == 0.0);
    // Compiled chunks cannot be loaded, text chunks can.
    Simulation chunks = Simulation::from_config(ballistic(R"json({"setup": {"variables": {
        "text": {"lua": "function() return load('return 7')() end"},
        "binary": {"lua": "function() return select('#', load(string.dump(function() end), 'x', 'b')) end"}}}})json"));
    CHECK(chunks.get("text") == 7.0);
    CHECK(chunks.status().failed());
    CHECK(chunks.status().message.find("only text chunks can be loaded") != std::string::npos);
}

TEST_CASE("every run starts a fresh Lua state, so runs repeat exactly") {
    const json c = ballistic(R"json({
        "run": { "lua": { "scripts": { "s": { "code": [
            "calls = 0",
            "function noisy() flukt.set('noise', math.random()) end",
            "function counted() calls = calls + 1; flukt.set('calls', calls) end"
        ] } } } },
        "setup": { "variables": { "noise": { "initial": 0 }, "calls": { "initial": 0 } },
                   "events": { "e": { "when": "time >= 1", "lua": "noisy" } },
                   "lua_after_step": "counted" }
    })json");
    Simulation a = Simulation::from_config(c);
    Simulation b = Simulation::from_config(c);
    a.run();
    b.run();
    CHECK(a.get("noise") == b.get("noise"));
    CHECK(a.get("noise") > 0.0);
    // No callback after the step that ended the run.
    CHECK(a.get("calls") == static_cast<double>(a.statistics().steps - 1));
    // A copy starts its Lua state afresh: the global counter begins again, the stored copy of
    // it carries over.
    Simulation c1 = Simulation::from_config(c);
    c1.advance_to(2.0);
    const double before = c1.get("calls");
    Simulation c2 = c1;
    c2.step();
    CHECK(c2.get("calls") == 1.0);
    c1.step();
    CHECK(c1.get("calls") == before + 1.0);
    // initialize() starts afresh too.
    a.initialize();
    a.run();
    CHECK(a.get("noise") == b.get("noise"));
    // Batches on threads give the same results as single runs.
    Batch batch(c);
    BatchOptions options;
    options.outputs = {"noise", "calls", "state.position.x"};
    options.threads = 4;
    const auto results = batch.run(std::vector<Variant>(8), options);
    for (const BatchResult& r : results) {
        CHECK(r.outputs ==
              std::vector<double>{b.get("noise"), b.get("calls"), b.get("state.position.x")});
    }
}

TEST_CASE("scripts in included files are named relative to the file that names them") {
    auto files = std::make_shared<MemoryFiles>();
    files->files["cfg/main.jsonc"] = R"json({
        "format_version": 1,
        "include": "parts/vehicle.jsonc",
        "run": { "central_body": "flat_earth", "lua": { "scripts": { "guidance": "guidance.lua" } } },
        "setup": { "variables": { "g": { "lua": "guidance_value" }, "a": { "lua": "aero_value" } },
                   "stop": "time >= 1" }
    })json";
    files->files["cfg/parts/vehicle.jsonc"] = R"json({
        "format_version": 1,
        "run": { "lua": { "scripts": { "aero": "lua/aero.lua" } } }
    })json";
    files->files["cfg/parts/lua/aero.lua"] = "function aero_value() return 1 end\n";
    files->files["cfg/guidance.lua"] = "function guidance_value() return 2 end\n";
    SetupOptions options;
    options.files = files;
    Simulation sim = Simulation::from_file("cfg/main.jsonc", options);
    CHECK(sim.get("a") == 1.0);
    CHECK(sim.get("g") == 2.0);
    const json scripts = sim.resolved_config().at("run").at("lua").at("scripts");
    CHECK(scripts.at("aero") == "parts/lua/aero.lua");
}

TEST_CASE("a host can refuse the Lua libraries that reach outside the simulation") {
    json c = ballistic();
    c["run"]["lua"]["libraries"] = {"utf8", "io", "coroutine"};
    // Unlimited by default.
    CHECK_NOTHROW((void)Simulation::from_config(c));
    // None allowed: io is refused, at its place; utf8 and coroutine need no permission.
    SetupOptions none;
    none.allowed_lua_libraries = std::vector<std::string>{};
    CHECK_THROWS_WITH((void)Simulation::from_config(c, {}, none),
                      doctest::Contains("run.lua.libraries[1]: the Lua library 'io' is not "
                                        "allowed here"));
    c["run"]["lua"]["libraries"] = {"utf8", "coroutine"};
    CHECK_NOTHROW((void)Simulation::from_config(c, {}, none));
    // The ones allowed can be opened, the others not.
    SetupOptions some;
    some.allowed_lua_libraries = std::vector<std::string>{"io"};
    c["run"]["lua"]["libraries"] = {"io"};
    CHECK_NOTHROW((void)Simulation::from_config(c, {}, some));
    for (const char* name : {"os", "package", "debug"}) {
        c["run"]["lua"]["libraries"] = {"io", name};
        CHECK_THROWS_WITH((void)Simulation::from_config(c, {}, some),
                          doctest::Contains(std::string("--allow-lua ") + name + " allows it"));
    }
}

#else

TEST_CASE("without Lua, a configuration that uses it is refused at setup") {
    CHECK_THROWS_WITH(
        (void)build_model(ballistic(
            R"json({"setup": {"variables": {"v": {"lua": "function() return 1 end"}}}})json")),
        doctest::Contains("has no Lua"));
}

#endif
