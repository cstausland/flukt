// Milestone 19: vehicle files. One flying object described apart from the scenarios that fly
// it: parameters, inputs, outputs, modes and profiles, and the rules that keep the vehicle and
// the scenario apart.

#include <flukt/flukt.hpp>
#include <flukt/io/sha256.hpp>
#include <flukt/math/quat.hpp>

#include <doctest/doctest.h>

#include <memory>
#include <string>
#include <vector>

using namespace flukt;

namespace {

// A small rocket over a flat Earth.
const std::string rocket = R"json({
  "format_version": 1,
  "kind": "vehicle",
  "name": "Test rocket",
  "version": "2.1.0",
  "license": "MIT",
  "authors": ["Flukt tests"],
  "parameters": {
    "dry_mass": { "value": 20.0, "unit": "kg", "range": [10, 30], "description": "Mass without propellant" },
    "thrust_factor": { "value": 1.0, "unit": "1", "range": [0.8, 1.2],
                       "uncertainty": { "normal": { "sd": 0.02 } } }
  },
  "inputs": {
    "throttle": { "unit": "1", "description": "Throttle setting" },
    "chute_factor": { "unit": "1", "default": 1.0 }
  },
  "outputs": { "thrust.force": "Thrust", "vehicle.propellant.mass": "Propellant left" },
  "setup": {
    "vehicle": {
      "reference_area": 0.02,
      "parts": {
        "structure": { "mass": "dry_mass", "center_of_mass": [-1, 0, 0] },
        "propellant": { "mass": { "initial": 5.0, "rate": "-thrust.mass_flow" },
                        "center_of_mass": [-1.5, 0, 0] }
      }
    },
    "models": {
      "thrust": { "type": "thrust", "reference_force": "1000 * thrust_factor * throttle",
                  "specific_impulse": 200 },
      "drag": { "type": "drag_only",
                "cd": { "table": "data/cd.csv", "inputs": ["aero.mach"], "out_of_range": "clamp" } }
    },
    "motion": "3dof",
    "events": { "apogee": { "when": "state.velocity.z >= 0" } }
  },
  "modes": {
    "chute": { "models": { "drag": null, "chute": { "type": "drag_only", "cd": "1.5 * chute_factor" } } }
  },
  "profiles": {
    "nominal": { "description": "Burn, coast, parachute", "phases": [
      { "name": "boost", "until": "vehicle.propellant.mass <= 0" },
      { "name": "coast", "models": { "thrust": { "active": false } }, "until": "state.velocity.z >= 0" },
      { "name": "descent", "modes": ["chute"] }
    ] },
    "ballistic": { "phases": [
      { "name": "boost", "until": "vehicle.propellant.mass <= 0" },
      { "name": "coast", "models": { "thrust": { "active": false } } }
    ] }
  },
  "default_profile": "nominal",
  "extensions": { "example.viewer": { "version": 1, "model": "rocket.glb" } }
})json";

const std::string cd_table = "mach,cd\n0,0.4\n5,0.5\n";

// A scenario that flies it.
json scenario() {
    return json::parse(R"json({
      "format_version": 1,
      "vehicle": { "file": "vehicles/rocket.jsonc", "inputs": { "throttle": 1.0 } },
      "run": { "central_body": "flat_earth" },
      "setup": {
        "models": { "gravity": { "type": "constant" }, "atmosphere": { "type": "us1976" } },
        "initial_state": { "position": { "local": { "altitude": 2.0 } },
                           "velocity": { "launch": { "speed": 30.0, "azimuth": 0, "elevation": 1.4 } } },
        "record": { "flight": { "variables": ["time", "dry_mass", "vehicle.mass", "geo.altitude"],
                                "every": 0.5 } },
        "stop": "geo.altitude < 0"
      }
    })json");
}

struct Files {
    std::shared_ptr<MemoryFileProvider> provider = std::make_shared<MemoryFileProvider>();
    Files(const std::string& vehicle = rocket) {
        provider->add("vehicles/rocket.jsonc", vehicle);
        provider->add("vehicles/data/cd.csv", cd_table);
    }
    SetupOptions options() const {
        SetupOptions o;
        o.files = provider;
        return o;
    }
};

std::shared_ptr<const Model> build(const json& config, const Files& files = Files()) {
    return build_model(config, "", files.options());
}

std::vector<std::string> phase_names(const Model& m) {
    std::vector<std::string> names;
    for (const json& p : m.resolved.at("phases")) {
        names.push_back(p.at("name").get<std::string>());
    }
    return names;
}

json phase_settings(const Model& m, const std::string& name) {
    for (const json& p : m.resolved.at("phases")) {
        if (p.at("name") == name) {
            return p.at("settings");
        }
    }
    FAIL("no phase " << name);
    return json();
}

/// The message of the ConfigError that setting up `config` throws.
std::string setup_error(const json& config, const Files& files = Files()) {
    try {
        build(config, files);
    } catch (const ConfigError& e) {
        return e.what();
    }
    return "no error";
}

std::string with(const std::string& text, const std::string& from, const std::string& to) {
    std::string out = text;
    const std::size_t pos = out.find(from);
    REQUIRE(pos != std::string::npos);
    out.replace(pos, from.size(), to);
    return out;
}

bool has(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

} // namespace

TEST_CASE("a scenario flies a vehicle file on its default profile") {
    const auto model = build(scenario());
    CHECK(phase_names(*model) == std::vector<std::string>{"boost", "coast", "descent"});
    Simulation sim(model);
    REQUIRE(sim.run().finished());
    CHECK(sim.phase() == "descent");
    CHECK(sim.get("dry_mass") == 20.0);
    CHECK(sim.get("vehicle.mass") == doctest::Approx(20.0).epsilon(1e-9));
    bool apogee = false;
    for (const LogEntry& e : sim.events()) {
        apogee = apogee || has(e.text, "apogee");
    }
    CHECK(apogee);

    // The record of the results names the vehicle, and its table is among the files read.
    const json& v = model->provenance.at("vehicle");
    CHECK(v.at("name") == "Test rocket");
    CHECK(v.at("version") == "2.1.0");
    CHECK(v.at("profile") == "nominal");
    CHECK(v.at("file") == "vehicles/rocket.jsonc");
    CHECK(v.at("sha256") == sha256_hex(rocket));
    CHECK(v.at("parameters").at("dry_mass") == 20.0);
    CHECK(v.at("parameters").at("thrust_factor") == 1.0);
    bool table = false;
    for (const json& f : model->provenance.at("files")) {
        table = table || f.at("file") == "vehicles/data/cd.csv";
    }
    CHECK(table);
    const std::string csv = sim.csv("flight");
    CHECK(has(csv, "# vehicle Test rocket 2.1.0, profile nominal, file vehicles/rocket.jsonc, "
                   "sha256 " + sha256_hex(rocket) + "\n"));
    CHECK(has(csv, "# vehicle parameters dry_mass 20.0, thrust_factor 1.0\n"));

    // Parameters and inputs carry their units.
    const Recording& r = sim.results("flight");
    CHECK(r.units.at(1) == "kg");

    // The extensions are for other tools: not in the resolved configuration.
    CHECK(!has(model->resolved.dump(), "example.viewer"));
}

TEST_CASE("the scenario sets the vehicle's parameters and defines its inputs") {
    json c = scenario();
    c["vehicle"]["parameters"]["dry_mass"] = 25.0;
    c["vehicle"]["inputs"]["chute_factor"] = "2 * 1.0";
    Simulation sim(build(c));
    CHECK(sim.get("vehicle.mass") == doctest::Approx(30.0));
    CHECK(build(c)->provenance.at("vehicle").at("parameters").at("dry_mass") == 25.0);
    REQUIRE(sim.run().finished());
    CHECK(sim.get("chute.cd") == doctest::Approx(3.0));

    // Outside the range, unknown, missing.
    c["vehicle"]["parameters"]["dry_mass"] = 35.0;
    CHECK(has(setup_error(c), "vehicle.parameters.dry_mass: 'dry_mass' is 35 kg, outside the "
                              "vehicle's range [10, 30]"));
    c["vehicle"]["parameters"] = {{"dry_mas", 20.0}};
    CHECK(has(setup_error(c), "the vehicle has no parameter 'dry_mas'. Did you mean 'dry_mass'?"));
    c = scenario();
    c["vehicle"]["inputs"].erase("throttle");
    CHECK(has(setup_error(c), "the vehicle needs its input 'throttle' (Throttle setting)"));
    c["vehicle"]["inputs"]["thrust_factor"] = 1.0;
    CHECK(has(setup_error(c), "the vehicle has no input 'thrust_factor'"));

    // A run that starts a parameter outside its range does not start.
    const auto model = build(scenario());
    CHECK_THROWS_WITH_AS((void)Simulation(model, {{"dry_mass", 40.0}}),
                         "the vehicle's parameter 'dry_mass' is 40 kg, outside its range [10, 30] kg",
                         Error);
    Simulation inside(model, {{"dry_mass", 12.0}});
    CHECK(inside.get("vehicle.mass") == doctest::Approx(17.0));
}

TEST_CASE("a scenario picks a profile, changes its phases or gives its own") {
    json c = scenario();
    c["vehicle"]["profile"] = "ballistic";
    const auto ballistic = build(c);
    CHECK(phase_names(*ballistic) == std::vector<std::string>{"boost", "coast"});
    CHECK(ballistic->provenance.at("vehicle").at("profile") == "ballistic");

    // Changes by name: the scenario ends the coast after three seconds, and loosens its
    // integrator.
    c = scenario();
    c["phases"] = json::parse(R"({"coast": {"until": "phase.time >= 3", "integrator": {"rtol": 1e-6}},
                                  "descent": {"models": {"chute": {"cd": 2.0}}}})");
    const auto changed = build(c);
    Simulation sim(changed);
    REQUIRE(sim.run().finished());
    CHECK(phase_settings(*changed, "coast").at("integrator").at("rtol") == 1e-6);
    CHECK(phase_settings(*changed, "descent").at("models").at("chute").at("cd") == 2.0);
    double coast_start = -1.0;
    double coast_end = -1.0;
    for (const LogEntry& e : sim.events()) {
        if (has(e.text, "phase 'coast' started")) {
            coast_start = e.time;
        }
        if (has(e.text, "phase 'coast' ended: \"phase.time >= 3\"")) {
            coast_end = e.time;
        }
    }
    CHECK(coast_start > 9.0);
    CHECK(coast_end == doctest::Approx(coast_start + 3.0).epsilon(1e-12));

    c["phases"] = json::parse(R"({"cost": {"until": "time >= 3"}})");
    CHECK(has(setup_error(c), "phases.cost: the profile 'nominal' has no phase 'cost'. Did you "
                              "mean 'coast'? Its phases: boost, coast, descent."));
    c["phases"] = json::parse(R"({"coast": {"name": "glide"}})");
    CHECK(has(setup_error(c), "a change cannot rename a phase"));

    // The scenario's own phases replace the profile, and may use the vehicle's modes.
    c = scenario();
    c["phases"] = json::parse(R"([{"name": "up", "until": "vehicle.propellant.mass <= 0"},
                                  {"name": "down", "modes": "chute",
                                   "models": {"thrust": {"active": false}}}])");
    const auto own = build(c);
    CHECK(phase_names(*own) == std::vector<std::string>{"up", "down"});
    CHECK(own->provenance.at("vehicle").at("profile").is_null());
    CHECK(!phase_settings(*own, "down").at("models").contains("drag"));
    c["vehicle"]["profile"] = "nominal";
    CHECK(has(setup_error(c), "gives its own list of phases, which replaces the vehicle's profiles"));
    c["phases"][1]["modes"] = "parachute";
    c["vehicle"].erase("profile");
    CHECK(has(setup_error(c), "phases[1].modes: the vehicle has no mode 'parachute'"));

    c = scenario();
    c["vehicle"]["profile"] = "nominl";
    CHECK(has(setup_error(c), "the vehicle has no profile 'nominl'. Did you mean 'nominal'?"));
}

TEST_CASE("modes add their settings to a phase, and their removals hold") {
    const auto model = build(scenario());
    const json descent = phase_settings(*model, "descent");
    CHECK(!descent.at("models").contains("drag"));
    CHECK(descent.at("models").at("chute").at("type") == "drag_only");
    CHECK(phase_settings(*model, "coast").at("models").contains("drag"));
}

TEST_CASE("a scenario does not silently redefine what the vehicle defines") {
    json c = scenario();
    c["setup"]["variables"]["dry_mass"] = {{"initial", 22.0}};
    CHECK(has(setup_error(c), "setup.variables.dry_mass: the vehicle file defines the variable "
                              "'dry_mass'; it is a parameter of the vehicle"));
    c = scenario();
    c["setup"]["variables"]["throttle"] = 0.5;
    CHECK(has(setup_error(c), "it is an input of the vehicle"));
    c = scenario();
    c["setup"]["models"]["thrust"] = {{"type", "thrust"}, {"reference_force", 10.0}};
    CHECK(has(setup_error(c), "setup.models.thrust: the vehicle file defines the model 'thrust'; "
                              "a scenario changes the vehicle under \"vehicle\": {\"changes\""));
    c = scenario();
    c["setup"]["events"]["apogee"] = {{"when", "time > 1"}};
    CHECK(has(setup_error(c), "the vehicle file defines the event 'apogee'"));
    c = scenario();
    c["setup"]["vehicle"] = {{"reference_area", 0.03}};
    CHECK(has(setup_error(c), "setup.vehicle: the vehicle's mass properties belong to its vehicle "
                              "file"));
    c = scenario();
    c["setup"]["motion"] = "6dof";
    CHECK(has(setup_error(c), "setup.motion: the vehicle file sets \"motion\""));

    // The way to change it: under vehicle.changes.
    c = scenario();
    c["vehicle"]["changes"] = json::parse(R"({"vehicle": {"reference_area": 0.03},
                                              "models": {"drag": {"cd": 0.6}}})");
    const auto changed = build(c);
    CHECK(changed->resolved.at("phases")[0].at("settings").at("vehicle").at("reference_area") ==
          0.03);
    Simulation sim(changed);
    CHECK(sim.get("drag.cd") == doctest::Approx(0.6));
    c["vehicle"]["changes"] = json::parse(R"({"integrator": {"rtol": 1e-6}})");
    CHECK(has(setup_error(c), "vehicle.changes.integrator: \"integrator\" belongs to the scenario"));
    c["vehicle"]["changes"] = json::parse(R"({"models": {"gravity": {"type": "constant"}}})");
    CHECK(has(setup_error(c), "describes the world the vehicle flies in"));
}

TEST_CASE("a vehicle file holds the vehicle and nothing else") {
    const json c = scenario();
    // World models, scenario settings, unknown keys.
    CHECK(has(setup_error(c, Files(with(rocket, R"("models": {
      "thrust")", R"("models": { "atmosphere": { "type": "us1976" },
      "thrust")"))),
              "vehicles/rocket.jsonc: setup.models.atmosphere: a model of type 'us1976' "
              "(atmosphere) describes the world the vehicle flies in, so it belongs to the "
              "scenario"));
    CHECK(has(setup_error(c, Files(with(rocket, R"("motion": "3dof",)",
                                        R"("motion": "3dof", "integrator": {"rtol": 1e-9},)"))),
              "vehicles/rocket.jsonc: setup.integrator: \"integrator\" belongs to the scenario"));
    CHECK(has(setup_error(c, Files(with(rocket, R"("license": "MIT",)",
                                        R"("licence": "MIT",)"))),
              "unknown key 'licence'. Did you mean 'license'?"));
    CHECK(has(setup_error(c, Files(with(rocket, R"("kind": "vehicle",)", ""))),
              "a vehicle file says \"kind\": \"vehicle\"; this one has no \"kind\""));
    CHECK(has(setup_error(c, Files(with(rocket, R"("name": "Test rocket",)", ""))),
              "a vehicle file needs a \"name\""));
    CHECK(has(setup_error(c, Files(with(rocket, R"("default_profile": "nominal",)", ""))),
              "the vehicle has several profiles; name the one flown"));
    CHECK(has(setup_error(c, Files(with(rocket, R"("example.viewer")", R"("viewer")"))),
              "an extension is named \"owner.name\""));
    CHECK(has(setup_error(c, Files(with(rocket, R"("range": [10, 30])", R"("range": [30, 10])"))),
              "the minimum is above the maximum"));
    CHECK(has(setup_error(c, Files(with(rocket, R"("value": 20.0, "unit": "kg")",
                                        R"("value": 40.0, "unit": "kg")"))),
              "parameters.dry_mass.value: the value is outside the range"));
    CHECK(has(setup_error(c, Files(with(rocket, R"({ "normal": { "sd": 0.02 } })",
                                        R"({ "gaussian": { "sd": 0.02 } })"))),
              "unknown distribution 'gaussian'"));
    CHECK(has(setup_error(c, Files(with(rocket, R"("Thrust")", R"("Thrust",
      "thrust.forse": "Misspelt")"))),
              "the vehicle file lists the output 'thrust.forse', which is not a variable of this "
              "flight. Did you mean 'thrust.force'?"));

    // A vehicle refers to its own names, built-in variables, parameters and inputs only.
    json s = scenario();
    s["setup"]["variables"]["site_factor"] = 1.0;
    const std::string refers = setup_error(
        s, Files(with(rocket, R"("1000 * thrust_factor * throttle")",
                      R"("1000 * site_factor * throttle")")));
    CAPTURE(refers);
    CHECK(has(refers, "vehicles/rocket.jsonc: setup.models.thrust.reference_force: the vehicle "
                      "refers to 'site_factor', which only the scenario defines"));

    // A vehicle file is flown, not included or run.
    json inc = json::parse(R"({"format_version": 1, "include": ["vehicles/rocket.jsonc"]})");
    CHECK(has(setup_error(inc), "'vehicles/rocket.jsonc' is a vehicle file; a configuration flies "
                                "it with \"vehicle\""));
    CHECK(has(setup_error(json::parse(rocket)), "this is a vehicle file"));
}

TEST_CASE("problems in the vehicle's settings say they come from the vehicle file") {
    const std::string broken = with(rocket, R"("specific_impulse": 200)",
                                    R"("specific_impulse": "200 * no_such_variable")");
    const std::string message = setup_error(scenario(), Files(broken));
    CHECK(has(message, "no_such_variable"));
    CHECK(has(message, "(set in the vehicle file 'vehicles/rocket.jsonc', or changed by this "
                       "configuration)"));
}

TEST_CASE("an including scenario changes the profile of the vehicle its base flies") {
    Files files;
    // The base, in a folder of its own, names the vehicle file alone; the including file adds
    // the rest.
    json base_short = scenario();
    base_short["vehicle"] = "vehicles/rocket.jsonc";
    files.provider->add("short/base.jsonc", with(base_short.dump(), "vehicles/rocket.jsonc",
                                                 "../vehicles/rocket.jsonc"));
    const json top = json::parse(R"({"format_version": 1, "include": ["short/base.jsonc"],
                                     "vehicle": {"profile": "ballistic",
                                                 "inputs": {"throttle": 0.5}}})");
    const auto model = build(top, files);
    CHECK(phase_names(*model) == std::vector<std::string>{"boost", "coast"});
    Simulation sim(model);
    CHECK(sim.get("thrust.reference_force") == doctest::Approx(500.0));
    CHECK(model->provenance.at("vehicle").at("file") == "vehicles/rocket.jsonc");
}

TEST_CASE("read_vehicle gives tools what they need to offer a vehicle") {
    const Files files;
    const json v = read_vehicle("vehicles/rocket.jsonc", "", *files.provider,
                                *ModelRegistry::with_builtins());
    CHECK(v.at("name") == "Test rocket");
    CHECK(v.at("version") == "2.1.0");
    CHECK(v.at("sha256") == sha256_hex(rocket));
    CHECK(v.at("parameters").at("dry_mass").at("value") == 20.0);
    CHECK(v.at("parameters").at("dry_mass").at("range") == json::array({10, 30}));
    CHECK(v.at("inputs").at("chute_factor").at("default") == 1.0);
    CHECK(!v.at("inputs").at("throttle").contains("default"));
    CHECK(v.at("outputs").at("thrust.force") == "Thrust");
    CHECK(v.at("modes") == json::array({"chute"}));
    CHECK(v.at("profiles").at("nominal").at("phases") ==
          json::array({"boost", "coast", "descent"}));
    CHECK(v.at("profiles").at("nominal").at("description") == "Burn, coast, parachute");
    CHECK(v.at("default_profile") == "nominal");
    CHECK(v.at("extensions").at("example.viewer").at("model") == "rocket.glb");
    CHECK_THROWS_AS((void)read_vehicle("vehicles/none.jsonc", "", *files.provider,
                                 *ModelRegistry::with_builtins()),
                    ConfigError);
}

TEST_CASE("a parameter can name a stored variable that the vehicle's settings define") {
    // As the DAVE-ML models do: they define their inputs as stored variables.
    const std::string v = with(
        with(rocket, R"("dry_mass": { "value": 20.0, "unit": "kg")", R"("dry_mass": { "unit": "kg")"),
        R"("motion": "3dof",)", R"("motion": "3dof", "variables": { "dry_mass": { "initial": 21.0 } },)");
    const Files files(v);
    Simulation sim(build(scenario(), files));
    CHECK(sim.get("dry_mass") == 21.0);
    json c = scenario();
    c["vehicle"]["parameters"]["dry_mass"] = 24.0;
    CHECK(Simulation(build(c, files)).get("dry_mass") == 24.0);
    CHECK(read_vehicle("vehicles/rocket.jsonc", "", *files.provider,
                       *ModelRegistry::with_builtins())
              .at("parameters")
              .at("dry_mass")
              .at("value") == 21.0);
    // Not both.
    const std::string both = with(rocket, R"("motion": "3dof",)",
                                  R"("motion": "3dof", "variables": { "dry_mass": { "initial": 21.0 } },)");
    CHECK(has(setup_error(scenario(), Files(both)),
              "the vehicle's variables define 'dry_mass' already"));
}

TEST_CASE("scenarios without a vehicle file may carry extensions too") {
    json c = scenario();
    c["extensions"] = {{"example.viewer", {{"camera", "chase"}}}};
    CHECK_NOTHROW((void)build(c));
    c["extensions"] = {{"example.viewer", 3}};
    CHECK(has(setup_error(c), "extensions.example.viewer: an extension is an object"));
}

#ifdef FLUKT_WITH_LUA
TEST_CASE("a vehicle file brings its Lua scripts") {
    const std::string v = with(
        with(rocket, R"("kind": "vehicle",)",
             R"("kind": "vehicle", "lua": { "scripts": { "helpers": { "code": ["function twice(x) return 2 * x end"] } } },)"),
        R"("motion": "3dof",)",
        R"("motion": "3dof", "variables": { "double_dry": { "lua": "twice", "inputs": ["dry_mass"] } },)");
    const Files files(v);
    Simulation sim(build(scenario(), files));
    CHECK(sim.get("double_dry") == 40.0);
    json c = scenario();
    c["run"]["lua"]["scripts"]["helpers"] = {{"code", json::array({"x = 1"})}};
    CHECK(has(setup_error(c, files), "run.lua.scripts.helpers: the vehicle file has a Lua script "
                                     "of this name"));
}
#endif

// ---------------------------------------------------------------------------------------------
// Part 2: the envelope, uncertainties in Monte Carlo studies, releases and check cases.

namespace {

/// The test rocket with an envelope.
std::string with_envelope(const std::string& envelope) {
    return with(rocket, R"("default_profile": "nominal",)",
                R"("default_profile": "nominal", "envelope": )" + envelope + ",");
}

std::vector<std::string> log_texts(const Simulation& sim) {
    std::vector<std::string> out;
    for (const LogEntry& e : sim.events()) {
        out.push_back(e.text);
    }
    return out;
}

int count_starting(const std::vector<std::string>& texts, const std::string& start) {
    int n = 0;
    for (const std::string& t : texts) {
        n += t.starts_with(start) ? 1 : 0;
    }
    return n;
}

} // namespace

TEST_CASE("leaving the vehicle's envelope is logged, or ends the run") {
    const Files files(with_envelope(R"({ "aero.mach": { "max": 0.2 } })"));
    Simulation logged(build(scenario(), files));
    REQUIRE(logged.run().finished());
    CHECK(logged.phase() == "descent");
    CHECK(count_starting(log_texts(logged),
                         "outside the vehicle's envelope: aero.mach above 0.2") >= 1);

    json c = scenario();
    c["vehicle"]["outside_envelope"] = "stop";
    Simulation stopped(build(c, files));
    REQUIRE(stopped.run().finished());
    CHECK(stopped.status().message == "outside the vehicle's envelope: aero.mach above 0.2");
    CHECK(stopped.get("aero.mach") == doctest::Approx(0.2).epsilon(1e-9));
    CHECK(stopped.phase() == "boost");

    // Outside from the start: logged at once, or the run does not get going.
    const Files low(with_envelope(R"({ "geo.altitude": { "min": 5 } })"));
    Simulation from_start(build(scenario(), low));
    CHECK(count_starting(log_texts(from_start),
                         "outside the vehicle's envelope: geo.altitude below 5") == 1);
    Simulation ends_at_start(build(c, low));
    CHECK(ends_at_start.status().finished());
    CHECK(ends_at_start.time() == 0.0);

    // Mistakes.
    c["vehicle"]["outside_envelope"] = "halt";
    CHECK(has(setup_error(c, files), "vehicle.outside_envelope: expected \"warn\""));
    CHECK(has(setup_error(scenario(),
                          Files(with_envelope(R"({ "aero.mach": { "min": 2, "max": 1 } })"))),
              "vehicles/rocket.jsonc: envelope.aero.mach: \"max\" must be above \"min\""));
    CHECK(has(setup_error(scenario(), Files(with_envelope(R"({ "aero.mach": {} })"))),
              "give \"min\", \"max\" or both"));
    CHECK(has(setup_error(scenario(), Files(with_envelope(R"({ "aero.mash": { "max": 1 } })"))),
              "aero.mash"));
    json s = scenario();
    s["setup"]["variables"]["site_limit"] = 1.0;
    CHECK(has(setup_error(s, Files(with_envelope(R"({ "site_limit": { "max": 2 } })"))),
              "the vehicle refers to 'site_limit', which only the scenario defines"));
}

TEST_CASE("a Monte Carlo study draws the vehicle's uncertainties when it asks to") {
    const Files files;
    json c = scenario();
    c["monte_carlo"] = json::parse(R"({"runs": 10, "vehicle_uncertainties": true,
                                       "outputs": ["time"]})");
    MonteCarloSpec spec = parse_monte_carlo(monte_carlo_section(c, "", files.options()));
    REQUIRE(spec.dispersions.size() == 1);
    CHECK(spec.dispersions[0].variable == "thrust_factor");
    CHECK(spec.dispersions[0].kind == Dispersion::Kind::normal);
    CHECK(spec.dispersions[0].mean == 1.0);
    CHECK(spec.dispersions[0].sd == 0.02);

    // Centred on the value the scenario gives; the study's own dispersion wins.
    c["vehicle"]["parameters"]["thrust_factor"] = 1.1;
    spec = parse_monte_carlo(monte_carlo_section(c, "", files.options()));
    CHECK(spec.dispersions[0].mean == 1.1);
    c["monte_carlo"]["dispersions"]["thrust_factor"] = {{"uniform", {{"min", 0.9}, {"max", 1.0}}}};
    spec = parse_monte_carlo(monte_carlo_section(c, "", files.options()));
    REQUIRE(spec.dispersions.size() == 1);
    CHECK(spec.dispersions[0].kind == Dispersion::Kind::uniform);

    // Truncated normal and uniform deviations become bounds around the value.
    const std::string other =
        with(with(rocket, R"({ "normal": { "sd": 0.02 } })",
                  R"({ "truncated_normal": { "sd": 0.02, "min": -0.05, "max": 0.05 } })"),
             R"("description": "Mass without propellant" })",
             R"("description": "Mass without propellant", "uncertainty": { "uniform": { "min": -1, "max": 2 } } })");
    json d = scenario();
    d["monte_carlo"] =
        json::parse(R"({"runs": 4, "vehicle_uncertainties": ["dry_mass", "thrust_factor"]})");
    const Files other_files(other);
    spec = parse_monte_carlo(monte_carlo_section(d, "", other_files.options()));
    REQUIRE(spec.dispersions.size() == 2);
    for (const Dispersion& x : spec.dispersions) {
        if (x.variable == "dry_mass") {
            CHECK(x.kind == Dispersion::Kind::uniform);
            CHECK(x.min == 19.0);
            CHECK(x.max == 22.0);
        } else {
            CHECK(x.kind == Dispersion::Kind::truncated_normal);
            CHECK(x.mean == 1.0);
            CHECK(x.min == doctest::Approx(0.95));
            CHECK(x.max == doctest::Approx(1.05));
        }
    }
    // The runs fly with the drawn values.
    const Batch batch(d, "", other_files.options());
    for (const BatchResult& r : batch.run(monte_carlo_variants(spec), spec.options)) {
        CHECK(r.status.finished());
    }

    d["monte_carlo"]["vehicle_uncertainties"] = json::array({"chute_factor"});
    CHECK_THROWS_WITH_AS((void)monte_carlo_section(d, "", other_files.options()),
                         doctest::Contains("no parameter 'chute_factor' with an uncertainty"),
                         ConfigError);
    d["monte_carlo"]["vehicle_uncertainties"] = "all";
    CHECK_THROWS_AS((void)monte_carlo_section(d, "", other_files.options()), ConfigError);
    const json plain = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
                                       "monte_carlo": {"vehicle_uncertainties": true}})");
    CHECK_THROWS_WITH_AS((void)monte_carlo_section(plain), doctest::Contains("flies none"),
                         ConfigError);
}

TEST_CASE("an initial attitude can be a quaternion relative to north-east-down") {
    json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 1, 1]},
                "models": {"gravity": {"type": "constant"}},
                "initial_state": {"position": {"local": {"altitude": 100}}}, "stop": "time >= 1"}})");
    const Quat q = from_euler(EulerAngles{0.3, -0.2, 1.1});
    c["setup"]["initial_state"]["attitude"] = {{"quaternion", {q.w, q.x, q.y, q.z}}};
    Simulation sim(build_model(c));
    CHECK(sim.get("body.yaw") == doctest::Approx(0.3).epsilon(1e-13));
    CHECK(sim.get("body.pitch") == doctest::Approx(-0.2).epsilon(1e-13));
    CHECK(sim.get("body.roll") == doctest::Approx(1.1).epsilon(1e-13));
    c["setup"]["initial_state"]["attitude"] = {{"quaternion", {0, 0, 0}}};
    CHECK_THROWS_AS((void)build_model(c), ConfigError);
}

TEST_CASE("a release records a body's state, ready for a run of its own") {
    // A body pointing straight up, pitching at 0.1 rad/s; a piece 10 m behind its centre of
    // mass leaves at the start: 10 m lower, moving north at 1 m/s (the rotation times the arm).
    const json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"motion": "6dof",
                "vehicle": {"mass": 10, "inertia": [1, 1, 1], "center_of_mass": [-2, 0, 0]},
                "models": {"gravity": {"type": "constant"}},
                "initial_state": {"position": {"local": {"altitude": 100}},
                                  "attitude": {"euler": {"yaw": 0, "pitch": 1.5707963267948966, "roll": 0}},
                                  "angular_velocity": {"earth": [0, 0.1, 0]}},
                "stop": "time >= 1"},
      "phases": [{"name": "go", "releases": [{"name": "piece", "vehicle": "piece.jsonc",
                   "profile": "falling", "position": [-12, 0, 0],
                   "parameters": {"half_mass": "vehicle.mass / 2"}}]}]})");
    Simulation sim(build_model(c));
    REQUIRE(sim.releases().size() == 1);
    const json& r = sim.releases()[0];
    CHECK(r.at("name") == "piece");
    CHECK(r.at("phase") == "go");
    CHECK(r.at("time") == 0.0);
    CHECK(!r.contains("epoch"));
    CHECK(r.at("vehicle") == "piece.jsonc");
    CHECK(r.at("profile") == "falling");
    CHECK(r.at("parameters").at("half_mass") == 5.0);
    const json& s = r.at("initial_state");
    CHECK(s.at("position").at("local").at("altitude").get<double>() == doctest::Approx(90.0));
    CHECK(std::abs(s.at("position").at("local").at("north").get<double>()) < 1e-12);
    const json& v = s.at("velocity").at("ned");
    CHECK(v[0].get<double>() == doctest::Approx(1.0));
    CHECK(std::abs(v[1].get<double>()) < 1e-12);
    CHECK(std::abs(v[2].get<double>()) < 1e-12);
    CHECK(s.at("angular_velocity").at("earth")[1].get<double>() == doctest::Approx(0.1));
    bool logged = false;
    for (const LogEntry& e : sim.events()) {
        logged = logged || e.text == "released 'piece'";
    }
    CHECK(logged);

    // The record starts a run of its own where the piece is.
    json piece = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"motion": "6dof", "vehicle": {"mass": 5, "inertia": [1, 1, 1]},
                "models": {"gravity": {"type": "constant"}}, "stop": "time >= 1"}})");
    piece["setup"]["initial_state"] = s;
    Simulation flown(build_model(piece));
    CHECK(flown.get("geo.altitude") == doctest::Approx(90.0));
    CHECK(flown.get_values("geo.velocity_ned")[0] == doctest::Approx(1.0));
    CHECK(flown.get("body.pitch") == doctest::Approx(1.5707963267948966).epsilon(1e-7));
    CHECK(flown.get_values("body.angular_velocity_earth")[1] == doctest::Approx(0.1));

    // Mistakes.
    json bad = c;
    bad["phases"][0]["releases"] = {{"name", "x"}};
    CHECK(has(setup_error(bad), "expected a list of released bodies"));
    bad["phases"][0]["releases"] = json::parse(R"([{"name": "a"}, {"name": "a"}])");
    CHECK(has(setup_error(bad), "this phase already releases a body named 'a'"));
    bad["phases"][0]["releases"] = json::parse(R"([{"name": "a", "position": [1, 2]}])");
    CHECK(has(setup_error(bad), "expected the body's centre of mass"));
    bad["phases"][0]["releases"] = json::parse(R"([{"nam": "a"}])");
    CHECK(has(setup_error(bad), "unknown key 'nam'"));
}

TEST_CASE("a released body continues where the vehicle left it, over the rotating Earth") {
    // A body flying and turning over the Earth; at 10 s a piece leaves at its centre of mass.
    // A run from the release's record starts where the body was, relative to the Earth.
    const json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial", "epoch": "2027-06-01T12:00:00Z"},
      "setup": {"motion": "6dof", "vehicle": {"mass": 100, "inertia": [5, 20, 20]},
                "models": {"gravity": {"type": "j2"}},
                "initial_state": {"position": {"geodetic": {"latitude": 0.6, "longitude": 0.2, "altitude": 20000}},
                                  "velocity": {"ned": [300, 150, -50]},
                                  "attitude": {"euler": {"yaw": 0.4, "pitch": 0.3, "roll": 0.2}},
                                  "angular_velocity": {"earth": [0.05, -0.02, 0.03]}},
                "stop": "time >= 20"},
      "phases": [{"name": "before", "until": "time >= 10"},
                 {"name": "after", "releases": [{"name": "piece"}]}]})");
    Simulation sim(build_model(c));
    sim.advance_to(10.0);
    REQUIRE(sim.releases().size() == 1);
    const json& r = sim.releases()[0];
    json piece = c;
    piece.erase("phases");
    piece["run"]["epoch"] = r.at("epoch");
    piece["setup"]["initial_state"] = r.at("initial_state");
    Simulation flown(build_model(piece));
    CHECK(flown.get("geo.latitude") == doctest::Approx(sim.get("geo.latitude")).epsilon(1e-13));
    CHECK(flown.get("geo.longitude") == doctest::Approx(sim.get("geo.longitude")).epsilon(1e-13));
    CHECK(flown.get("geo.altitude") == doctest::Approx(sim.get("geo.altitude")).epsilon(1e-10));
    for (std::size_t k = 0; k < 3; ++k) {
        CHECK(flown.get_values("geo.velocity_ned")[k] ==
              doctest::Approx(sim.get_values("geo.velocity_ned")[k]).epsilon(1e-9));
        CHECK(flown.get_values("body.angular_velocity_earth")[k] ==
              doctest::Approx(sim.get_values("body.angular_velocity_earth")[k]).epsilon(1e-12));
    }
    for (const char* angle : {"body.yaw", "body.pitch", "body.roll"}) {
        CHECK(flown.get(angle) == doctest::Approx(sim.get(angle)).epsilon(1e-12));
    }
    // And both fly on alike, within the integrators' tolerances (their steps differ).
    sim.advance_to(15.0);
    flown.advance_to(5.0);
    CHECK(flown.get("geo.altitude") == doctest::Approx(sim.get("geo.altitude")).epsilon(1e-7));
    CHECK(flown.get("body.yaw") == doctest::Approx(sim.get("body.yaw")).epsilon(1e-6));
}

TEST_CASE("a vehicle's check cases run and compare with their references") {
    const std::string checked = with(rocket, R"("default_profile": "nominal",)",
        R"("default_profile": "nominal",
           "checks": [{ "name": "short", "scenario": "checks/short.jsonc", "recorder": "flight",
                        "reference": "checks/short.csv",
                        "tolerances": { "default": { "rtol": 1e-9, "atol": 1e-9 } } }],)");
    json check_scenario = scenario();
    check_scenario["vehicle"]["file"] = "../rocket.jsonc";
    check_scenario["setup"]["stop"] = "time >= 5";
    const Files files(checked);
    files.provider->add("vehicles/checks/short.jsonc", check_scenario.dump());
    // The reference: this version's own result.
    Simulation sim(build_model(check_scenario, "vehicles/checks", files.options()));
    REQUIRE(sim.run().finished());
    const std::string reference = sim.csv("flight");
    files.provider->add("vehicles/checks/short.csv", reference);

    const json set_up = check_vehicle("vehicles/rocket.jsonc", false, "", files.options());
    CHECK(set_up.at("passed") == true);
    CHECK(set_up.at("checks")[0].at("ran") == false);
    const json ran = check_vehicle("vehicles/rocket.jsonc", true, "", files.options());
    CHECK(ran.at("passed") == true);
    CHECK(ran.at("checks")[0].at("rows") == sim.results("flight").rows());
    CHECK(ran.at("vehicle").at("checks")[0].at("name") == "short");

    // A reference at other times, and one that differs.
    std::string moved = reference;
    const std::size_t at = moved.find("\n2,");
    REQUIRE(at != std::string::npos);
    moved.replace(at, 3, "\n2.25,");
    files.provider->add("vehicles/checks/short.csv", moved);
    const json other_times = check_vehicle("vehicles/rocket.jsonc", true, "", files.options());
    CHECK(other_times.at("passed") == false);
    CHECK(has(other_times.at("checks")[0].at("message").get<std::string>(),
              "the recorder has no row at the reference's time 2.25 s"));

    // A time that moved a little (as located times do with other steps) matches within the
    // tolerance of "time", and its difference is reported.
    std::string nudged = reference;
    nudged.replace(at, 3, "\n2.0000001,");
    files.provider->add("vehicles/checks/short.csv", nudged);
    CHECK(check_vehicle("vehicles/rocket.jsonc", true, "", files.options()).at("passed") == false);
    const Files timed(with(checked, R"("tolerances": { "default": { "rtol": 1e-9, "atol": 1e-9 } })",
                           R"("tolerances": { "default": { "rtol": 1e-9, "atol": 1e-9 },
                                              "time": { "atol": 1e-6 } })"));
    timed.provider->add("vehicles/checks/short.jsonc", check_scenario.dump());
    timed.provider->add("vehicles/checks/short.csv", nudged);
    const json matched = check_vehicle("vehicles/rocket.jsonc", true, "", timed.options());
    CHECK(matched.at("passed") == true);
    const json& time_difference = matched.at("checks")[0].at("largest_differences").back();
    CHECK(time_difference.at("column") == "time");
    CHECK(time_difference.at("difference") == doctest::Approx(1e-7).epsilon(1e-6));
    CHECK(time_difference.at("allowed") == doctest::Approx(1e-6));

    std::string differs = reference;
    const std::size_t value = differs.find(",20,");
    REQUIRE(value != std::string::npos);
    differs.replace(value, 4, ",20.5,");
    files.provider->add("vehicles/checks/short.csv", differs);
    const json different = check_vehicle("vehicles/rocket.jsonc", true, "", files.options());
    CHECK(different.at("passed") == false);
    CHECK(!different.at("checks")[0].contains("message"));
    const json& worst = different.at("checks")[0].at("largest_differences")[0];
    CHECK(worst.at("column") == "dry_mass");
    CHECK(worst.at("difference") == doctest::Approx(0.5));

    // A column without a tolerance, a recorder the scenario lacks, a check case without a name.
    const Files no_tolerance(with(checked, R"("tolerances": { "default": { "rtol": 1e-9, "atol": 1e-9 } })",
                                  R"("tolerances": { "geo.altitude": { "atol": 0 } })"));
    no_tolerance.provider->add("vehicles/checks/short.jsonc", check_scenario.dump());
    no_tolerance.provider->add("vehicles/checks/short.csv", reference);
    CHECK(has(check_vehicle("vehicles/rocket.jsonc", true, "", no_tolerance.options())
                  .at("checks")[0]
                  .at("message")
                  .get<std::string>(),
              "no tolerance for the column 'dry_mass'"));
    const Files no_recorder(with(checked, R"("recorder": "flight")", R"("recorder": "flights")"));
    no_recorder.provider->add("vehicles/checks/short.jsonc", check_scenario.dump());
    CHECK(has(check_vehicle("vehicles/rocket.jsonc", false, "", no_recorder.options())
                  .at("checks")[0]
                  .at("message")
                  .get<std::string>(),
              "the scenario has no recorder 'flights'"));
    CHECK(has(setup_error(scenario(), Files(with(checked, R"("name": "short", )", ""))),
              "a check case needs \"name\""));

    // A reference written as JSON, the default format of results; not as Parquet.
    const Files as_json(with(checked, "checks/short.csv", "checks/short.json"));
    as_json.provider->add("vehicles/checks/short.jsonc", check_scenario.dump());
    as_json.provider->add("vehicles/checks/short.json", sim.recording("flight"));
    const json from_json = check_vehicle("vehicles/rocket.jsonc", true, "", as_json.options());
    CHECK(from_json.at("passed") == true);
    CHECK(from_json.at("checks")[0].at("rows") == sim.results("flight").rows());
    CHECK(has(setup_error(scenario(), Files(with(checked, "checks/short.csv",
                                                 "checks/short.parquet"))),
              "a reference is a .json or .csv file"));
}
