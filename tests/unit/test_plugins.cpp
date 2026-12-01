// Milestone 23: plugins, shared libraries with model and controller types (flukt_plugin.h). The
// example plugin (examples/plugins/airbrake) is built with the tests and loaded here.

#include <flukt/flukt.hpp>
#include <flukt/io/output.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

using namespace flukt;

#ifdef FLUKT_EXAMPLE_PLUGIN

namespace {

const std::string plugin_file = FLUKT_EXAMPLE_PLUGIN;
const std::string examples = std::string(FLUKT_SOURCE_DIR) + "/examples";

const PluginInfo& example_plugin() {
    return load_plugin(plugin_file);
}

std::string error_of(const json& config) {
    try {
        (void)Simulation(build_model(config, examples));
    } catch (const ConfigError& e) {
        return e.what();
    }
    return "no error";
}

bool has(const std::string& text, const std::string& part) {
    if (text.find(part) == std::string::npos) {
        MESSAGE(text);
        return false;
    }
    return true;
}

/// The small rocket, with its drag from `drag`.
json rocket(const json& drag) {
    json c = json::parse(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 2.0 } },
                               "velocity": { "launch": { "speed": 30.0, "azimuth": 0.0, "elevation": 1.4 } } },
            "vehicle": { "mass": { "initial": 25.0, "rate": "-thrust.mass_flow" }, "reference_area": 0.0177 },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "us1976" },
                "thrust": { "type": "thrust", "specific_impulse": 230.0,
                            "reference_force": { "table": "data/small_motor.csv", "inputs": ["phase.time"],
                                                 "out_of_range": "clamp" } } },
            "integrator": { "rtol": 1e-12, "atol": 1e-10 },
            "record": { "flight": { "variables": ["time", "geo.altitude", "geo.speed"], "every": 0.5 } },
            "stop": "geo.altitude < 0"
        }
    })");
    c["setup"]["models"]["drag"] = drag;
    return c;
}

} // namespace

TEST_CASE("a plugin is loaded once, and its types join the built-in ones") {
    const PluginInfo& p = example_plugin();
    CHECK(p.name == "example_airbrake");
    CHECK(p.version == "1.0.0");
    CHECK(p.sha256.size() == 64);
    CHECK(p.model_types == std::vector<std::string>{"drag_area", "first_order_lag"});
    CHECK(p.controller_types == std::vector<std::string>{"airbrake"});
    CHECK(&load_plugin(plugin_file) == &p); // the same file again
    const auto loaded = loaded_plugins();
    CHECK(std::any_of(loaded.begin(), loaded.end(),
                      [](const auto& l) { return l->name == "example_airbrake"; }));
    const auto registry = ModelRegistry::with_builtins();
    REQUIRE(registry->find("drag_area") != nullptr);
    CHECK(registry->find("drag_area")->plugin() == &p);
    CHECK(registry->find("drag_area")->role() == ModelRole::force);
    CHECK(registry->find_controller("airbrake") != nullptr);
    CHECK(registry->find("drag_only")->plugin() == nullptr);
    // The reference describes the plugin's types too.
    const std::string reference = reference_markdown(*registry);
    CHECK(has(reference, "#### `drag_area`"));
    CHECK(has(reference, "(plugin example_airbrake)"));
}

TEST_CASE("a plugin's model computes as a built-in model with the same physics") {
    (void)example_plugin();
    Simulation builtin(build_model(rocket({{"type", "drag_only"}, {"cd", 0.45}}), examples));
    Simulation plugin(
        build_model(rocket({{"type", "drag_area"}, {"cd_area", "0.45 * 0.0177"}}), examples));
    REQUIRE(builtin.run().finished());
    REQUIRE(plugin.run().finished());
    CHECK(plugin.time() == doctest::Approx(builtin.time()).epsilon(1e-12));
    const Recording& a = builtin.results("flight");
    const Recording& b = plugin.results("flight");
    REQUIRE(a.rows() == b.rows());
    for (std::size_t i = 0; i < a.rows(); ++i) {
        // Within 1e-11, and 1e-8 m at the landing, which the stop locates to its tolerance.
        CHECK(std::abs(b.data[1][i] - a.data[1][i]) <= 1e-11 * std::abs(a.data[1][i]) + 1e-8);
        CHECK(std::abs(b.data[2][i] - a.data[2][i]) <= 1e-11 * std::abs(a.data[2][i]) + 1e-8);
    }
    // The provenance names the plugin, in the results files too.
    const json& provenance = plugin.model().provenance;
    REQUIRE(provenance.contains("plugins"));
    CHECK(provenance.at("plugins")[0].at("name") == "example_airbrake");
    CHECK(provenance.at("plugins")[0].at("sha256") == example_plugin().sha256);
    CHECK(has(plugin.csv("flight"), "\n# plugin example_airbrake 1.0.0, file "));
    CHECK(!builtin.model().provenance.contains("plugins"));
}

TEST_CASE("a plugin's state is integrated: a first-order lag follows its exact solution") {
    (void)example_plugin();
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "plugins": ["example_airbrake"],
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "held",
            "models": { "gravity": { "type": "constant" },
                        "lag": { "type": "first_order_lag", "command": 2, "time_constant": 0.5 } },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 },
            "record": { "lag": { "variables": ["time", "lag.value", "lag.rate"], "every": 0.25 } },
            "stop": "time >= 3"
        }
    })");
    REQUIRE(sim.run().finished());
    const Recording& r = sim.results("lag");
    REQUIRE(r.rows() > 10);
    for (std::size_t i = 0; i < r.rows(); ++i) {
        const double t = r.data[0][i];
        CHECK(r.data[1][i] == doctest::Approx(2.0 * (1.0 - std::exp(-t / 0.5))).epsilon(1e-9));
        CHECK(r.data[2][i] == doctest::Approx(4.0 * std::exp(-t / 0.5)).epsilon(1e-9));
    }
}

TEST_CASE("a plugin's controller reads, assigns, logs and keeps its memory") {
    (void)example_plugin();
    const std::string path = examples + "/plugins/airbrake/airbrake_rocket.jsonc";
    const json config = parse_json(DiskFileProvider().read(path, ""), path);
    Simulation braked(build_model(config, parent_folder(path)));
    REQUIRE(braked.run().finished());
    int opened = 0;
    for (const LogEntry& e : braked.events()) {
        opened += e.text.starts_with("airbrake open at ") ? 1 : 0;
    }
    CHECK(opened == 1);
    CHECK(braked.get("airbrake.openings") == 1.0);
    // Without the brake the rocket climbs higher.
    json never = config;
    never["setup"]["controllers"]["airbrake"]["open_above"] = 1e9;
    Simulation unbraked(build_model(never, parent_folder(path)));
    REQUIRE(unbraked.run().finished());
    const auto apogee = [](const Simulation& s) {
        const auto& h = s.results("trajectory").column("geo.altitude");
        return *std::max_element(h.begin(), h.end());
    };
    MESSAGE("apogee " << apogee(braked) << " m with the airbrake, " << apogee(unbraked)
                      << " m without");
    CHECK(apogee(braked) < apogee(unbraked) - 50.0);
    CHECK(unbraked.get("airbrake.openings") == 0.0);
}

TEST_CASE("mistakes with plugins are reported clearly") {
    (void)example_plugin();
    CHECK(has(error_of(json::parse(R"({"format_version": 1, "plugins": ["no_such_plugin"],
                                       "run": {"central_body": "flat_earth"},
                                       "setup": {"models": {"gravity": {"type": "constant"}},
                                                 "stop": "time > 1"}})")),
              "plugins[0]: this needs the plugin 'no_such_plugin', which is not loaded"));
    CHECK(has(error_of(rocket({{"type", "drag_area"}})), "the model needs its parameter 'cd_area'"));
    json c = rocket({{"type", "drag_area"}, {"cd_area", 0.01}});
    c["setup"]["controllers"] = {{"brake", {{"type", "airbrake"}, {"rate", 10}, {"open_above", 100}}}};
    CHECK(has(error_of(c), "needs \"output\""));
    // A failure while the model computes ends the run with the plugin's message.
    Simulation negative(build_model(rocket({{"type", "drag_area"}, {"cd_area", -0.01}}), examples));
    CHECK(negative.run().failed());
    CHECK(has(negative.status().message, "model 'drag' failed: the drag area is negative"));
    // Files that are not plugins.
    CHECK_THROWS_WITH((void)load_plugin("no_such_file.dll"),
                      doctest::Contains("there is no plugin file 'no_such_file.dll'"));
    const std::string text_file = "flukt_test_not_a_plugin.dll";
    {
        std::ofstream out(text_file);
        out << "not a library\n";
    }
    CHECK_THROWS_WITH((void)load_plugin(text_file),
                      doctest::Contains("cannot load the plugin 'flukt_test_not_a_plugin.dll'"));
    std::remove(text_file.c_str());
}

#endif
