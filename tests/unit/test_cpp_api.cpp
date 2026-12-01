// Milestone 22: the C++ API as docs/cpp.md shows it. Options written with designated
// initializers, arrays of every kind passed as spans, host functions that take spans, and the
// concepts that constrain the public templates.

#include <flukt/flukt.hpp>
#include <flukt/math/roots.hpp>
#include <flukt/math/table.hpp>

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <vector>

using namespace flukt;

namespace {

/// A small rocket over a flat Earth whose drag coefficient comes from the host program and
/// whose engine the host's controller cuts off after two seconds.
const char* rocket = R"({"format_version": 1, "run": {"central_body": "flat_earth"},
  "setup": {"vehicle": {"mass": 2, "reference_area": 0.01},
            "variables": {"thrust": {"initial": 40}, "target": {"initial": [0, 0, 0]},
                          "drag_scale": {"callback": "scale", "inputs": ["aero.mach"]}},
            "models": {"gravity": {"type": "constant"}, "atmosphere": {"type": "us1976"},
                       "push": {"type": "force", "frame": "ned", "components": [0, 0, "-thrust"]},
                       "drag": {"type": "drag_only", "cd": "0.5 * drag_scale"}},
            "initial_state": {"velocity": {"ned": [0, 0, -10]}},
            "controllers": {"cutoff": {"callback": "cutoff", "rate": 10}},
            "stop": "time >= 5"}})";

std::shared_ptr<const Model> rocket_model() {
    auto callbacks = std::make_shared<Callbacks>();
    callbacks->functions["scale"] = [](std::span<const double> inputs) {
        return 1.0 + 0.1 * inputs[0];
    };
    callbacks->controllers["cutoff"] = [](ActionContext& c) {
        if (c.time() >= 2.0) {
            c.set("thrust", 0.0);
        }
        return std::numeric_limits<double>::quiet_NaN(); // keep the schedule
    };
    return build_model(parse_json(rocket, "rocket"), "", SetupOptions{.callbacks = callbacks});
}

} // namespace

TEST_CASE("the C++ API takes arrays of every kind as spans") {
    Simulation sim(rocket_model());
    const std::array<double, 3> a{1.0, 2.0, 3.0};
    sim.set_values("target", a);
    CHECK(sim.get_values("target") == std::vector<double>{1.0, 2.0, 3.0});
    const double c_array[3] = {4.0, 5.0, 6.0};
    sim.set_values("target", c_array);
    CHECK(sim.get("target.z") == 6.0);
    sim.set_values("target", {7.0, 8.0, 9.0});
    CHECK(sim.get("target.x") == 7.0);
    const std::vector<double> v{10.0, 11.0, 12.0};
    sim.set_values("target", v);
    CHECK(sim.get("target.y") == 11.0);
    // A span of the wrong length is refused with the reason.
    CHECK_THROWS_WITH((void)sim.derivative(0.0, std::span<const double>(v)),
                      doctest::Contains("values, not 3"));

    std::vector<double> y = sim.state();
    const std::vector<double> rates = sim.derivative(0.0, y);
    CHECK(rates.size() == y.size());
    y[0] += 1.0;
    sim.set_state(y);
    CHECK(sim.state()[0] == y[0]);
}

TEST_CASE("the C++ API's options read well with designated initializers") {
    const auto model = rocket_model();
    Simulation sim(model);
    sim.advance_to(1.0);
    const LinearModel lm = sim.linearize({.inputs = {"thrust"}, .outputs = {"geo.altitude"}});
    CHECK(lm.b.cols() == 1);
    CHECK(lm.c.rows() == 1);

    const Batch batch(model);
    const std::vector<BatchResult> results = batch.run(
        {Variant{.start_values = {{"thrust", 30.0}}}, Variant{.start_values = {{"thrust", 50.0}}}},
        BatchOptions{.outputs = {"geo.altitude"}, .threads = 2});
    REQUIRE(results.size() == 2);
    CHECK(results[0].status.finished());
    CHECK(results[1].outputs[0] > results[0].outputs[0]); // more thrust, higher

    // The host's controller cut the engine off.
    sim.run();
    CHECK(sim.get("thrust") == 0.0);
}

TEST_CASE("concepts say which callables the public templates take") {
    static_assert(ScalarFunction<decltype([](double t) { return 2.0 * t; })>);
    static_assert(!ScalarFunction<decltype([](const std::string& s) { return s.size(); })>);
    static_assert(!ScalarFunction<int>);
    static_assert(TimePredicate<decltype([](double t) { return t > 1.0; })>);
    static_assert(
        TableValues<decltype([](std::size_t i) { return 0.5 * static_cast<double>(i); })>);
    static_assert(!TableValues<decltype([](const std::string&) { return 1.0; })>);

    // Where sin(t) - 0.5 becomes positive between 0 and 1.
    const double t = locate_crossing([](double x) { return std::sin(x) - 0.5; }, 0.0, -0.5, 1.0,
                                     std::sin(1.0) - 0.5, false, 1e-14);
    CHECK(t == doctest::Approx(std::asin(0.5)).epsilon(1e-12));
}
