// Milestone 3 acceptance: a single-phase rocket flight through the framework matches the
// hand-written reference simulator, over the flat Earth and over the round Earth.

#include "reference_rocket.hpp"

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>

using namespace flukt;

namespace {

void compare(bool flat) {
    reference::RocketData data;
    if (!flat) {
        // In an Earth-centred frame positions are about 6400 km, so a relative tolerance of
        // 1e-9 allows centimetres per step, and rounding differences between the two codes
        // change the step sequence. With a tight tolerance both converge to the same answer.
        data.rtol = 1e-12;
        data.atol = 1e-9;
    }
    reference::Rocket ref(data, flat);
    const reference::Result expected = ref.run();
    REQUIRE(expected.time > 10.0);

    Simulation sim = Simulation::from_config(reference::rocket_config(data, flat));
    const RunStatus& status = sim.run();
    REQUIRE(status.finished());
    const std::vector<double> r = sim.get_values("state.position");
    const std::vector<double> v = sim.get_values("state.velocity");
    const double dt = sim.time() - expected.time;
    const double dr = norm(Vec3{r[0], r[1], r[2]} - expected.position);
    const double dv = norm(Vec3{v[0], v[1], v[2]} - expected.velocity);
    const std::string label = flat ? "flat Earth" : "round Earth";
    MESSAGE(label << ": flight time " << expected.time << " s, " << expected.steps
                  << " steps; differences: time " << dt << " s, position " << dr << " m, velocity "
                  << dv << " m/s");
    CHECK(std::abs(dt) < 1e-7);
    CHECK(dr < 1e-4);
    CHECK(dv < 1e-5);
    CHECK(sim.get("vehicle.mass") == doctest::Approx(expected.mass).epsilon(1e-10));
    if (flat) {
        // Identical arithmetic, step for step.
        CHECK(sim.statistics().steps == expected.steps);
    }
}

} // namespace

TEST_CASE("the framework matches the hand-written rocket over a flat Earth") {
    compare(true);
}

TEST_CASE("the framework matches the hand-written rocket over the round, rotating Earth") {
    compare(false);
}
