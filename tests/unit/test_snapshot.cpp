// Milestone 21, part 3: saving a run and restoring it. A restored run must continue exactly as
// the saved one: the same states, recordings, event log, releases and statistics, bit for bit.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <string>
#include <vector>

using namespace flukt;

namespace {

std::shared_ptr<const Model> example_model(const std::string& name, const json& changes = {}) {
    const std::string folder = std::string(FLUKT_SOURCE_DIR) + "/examples";
    json c = parse_json(DiskFileProvider().read(folder + "/" + name, ""), name);
    if (!changes.is_null()) {
        c.merge_patch(changes);
    }
    return build_model(c, folder);
}

/// Everything a run shows, to compare two runs.
struct Outcome {
    std::vector<double> state;
    std::vector<std::string> csv;
    std::vector<std::string> log;
    long long steps = 0, rejected = 0, evaluations = 0;
    std::string releases, status;
};

Outcome outcome(Simulation& sim) {
    Outcome o;
    o.state = sim.state();
    for (const std::string& r : sim.recorder_names()) {
        o.csv.push_back(sim.csv(r));
    }
    for (const LogEntry& e : sim.events()) {
        std::string line = std::to_string(e.time) + " " + e.phase + " " + e.text;
        for (double v : e.values) {
            line += " " + std::to_string(v);
        }
        o.log.push_back(line);
    }
    const RunStatistics st = sim.statistics();
    o.steps = st.steps;
    o.rejected = st.rejected_steps;
    o.evaluations = st.evaluations;
    o.releases = sim.releases().dump();
    o.status = sim.status().message;
    return o;
}

/// Runs to `t_save`; one copy continues to `t_end`, the other is saved, restored from its text
/// into a simulation of a freshly built model, and continues too. They must agree exactly.
void check_continuation(const std::string& name, double t_save, double t_end,
                        const json& changes = {}) {
    CAPTURE(name);
    const auto model = example_model(name, changes);
    Simulation a(model);
    a.advance_to(t_save);
    REQUIRE(a.status().running());
    const std::string text = a.save().dump();
    Simulation b = Simulation::restore(example_model(name, changes), parse_json(text, "snapshot"));
    CHECK(b.time() == a.time());
    CHECK(b.phase() == a.phase());
    if (t_end > 0.0) {
        a.advance_to(t_end);
        b.advance_to(t_end);
    } else {
        a.run();
        b.run();
    }
    const Outcome oa = outcome(a), ob = outcome(b);
    CHECK(oa.state == ob.state);
    CHECK(oa.csv == ob.csv);
    CHECK(oa.log == ob.log);
    CHECK(oa.steps == ob.steps);
    CHECK(oa.rejected == ob.rejected);
    CHECK(oa.evaluations == ob.evaluations);
    CHECK(oa.releases == ob.releases);
    CHECK(oa.status == ob.status);
}

} // namespace

TEST_CASE("restored runs continue exactly as the saved ones") {
    check_continuation("flat_earth_rocket.jsonc", 3.7, 0.0);
    check_continuation("six_dof_rocket.jsonc", 0.2, 0.0);  // on the rail
    check_continuation("six_dof_rocket.jsonc", 21.0, 0.0); // before the apogee event
    check_continuation("five_phase_rocket.jsonc", 4.0, 0.0);
    check_continuation("controlled_rocket.jsonc", 2.345, 0.0);
#if FLUKT_WITH_LUA
    check_continuation("lua_recovery.jsonc", 10.0, 0.0);
#endif
    check_continuation("launch_to_orbit.jsonc", 150.0, 0.0); // releases the first stage later
    check_continuation("rocket_sensors.jsonc", 5.0, 0.0);
    check_continuation("f16.jsonc", 20.0, 40.0);
    check_continuation("f16_turbulence.jsonc", 5.0, 12.0);
#if FLUKT_WITH_ERFA // the full Earth orientation
    check_continuation("satellite_orbit.jsonc", 3000.0, 9000.0); // through the shadow
    check_continuation("earth_orientation.jsonc", 1000.0, 3000.0);
#endif
}

TEST_CASE("a restored run carries its sensitivities on") {
    const json with = {{"run", {{"sensitivities", json::object()}}}};
    const auto model = example_model("six_dof_rocket.jsonc", with);
    Simulation a(model);
    a.advance_to(5.0);
    Simulation b = Simulation::restore(model, parse_json(a.save().dump(), "snapshot"));
    a.run();
    b.run();
    CHECK(a.sensitivities().state_transition.data() == b.sensitivities().state_transition.data());
}

TEST_CASE("a snapshot restores only into the model that made it") {
    const auto model = example_model("flat_earth_rocket.jsonc");
    Simulation a(model);
    a.advance_to(2.0);
    const json snapshot = a.save();
    // Without its recordings, the restored run records on from here.
    Simulation lean = Simulation::restore(model, a.save(false));
    CHECK(lean.results(lean.recorder_names()[0]).rows() == 0);
    lean.advance_to(3.0);
    CHECK(lean.results(lean.recorder_names()[0]).rows() > 0);

    const auto other = example_model("flat_earth_rocket.jsonc",
                                     {{"setup", {{"vehicle", {{"reference_area", 0.0051}}}}}});
    CHECK_THROWS_WITH_AS((void)Simulation::restore(other, snapshot),
                         doctest::Contains("saved from another configuration"), Error);
    json old = snapshot;
    old["software"]["version"] = "0.0.1";
    CHECK_THROWS_WITH_AS((void)Simulation::restore(model, old), doctest::Contains("saved by Flukt 0.0.1"),
                         Error);
    json damaged = snapshot;
    damaged.erase("values");
    CHECK_THROWS_WITH_AS((void)Simulation::restore(model, damaged), doctest::Contains("damaged"), Error);
    CHECK_THROWS_WITH_AS((void)Simulation::restore(model, json::object()),
                         doctest::Contains("not a saved simulation"), Error);
}
