// The changing mass: the vehicle's parts, the rates of its mass properties, and the terms of the
// equations of motion that a changing mass adds (jet damping, the changing inertia, the
// Coriolis force of the flow inside the vehicle).

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using namespace flukt;

namespace {

constexpr double pi = std::numbers::pi;

Vec3 vec(const Simulation& sim, std::string_view name) {
    const std::vector<double> v = sim.get_values(name);
    return {v[0], v[1], v[2]};
}

double at(const Vec3& v, int k) {
    return k == 0 ? v.x : (k == 1 ? v.y : v.z);
}

Mat3 mat(const Simulation& sim, std::string_view name) {
    return Mat3::load(sim.get_values(name).data());
}

/// A rocket in empty space with a constant mass flow through a nozzle 1.5 m behind its centre
/// of mass, whose propellant has the radii of gyration k_t (transverse) and k_a (axial).
std::string coasting_in_space(const std::string& rates, const std::string& motion = "\"6dof\"") {
    return R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": )" +
           motion + R"(,
            "initial_state": { "angular_velocity": { "inertial": )" +
           rates + R"cfg( } },
            "vehicle": {
                "mass": { "initial": 20.0, "rate": "-thrust.mass_flow" },
                "inertia": ["0.075 + 0.005 * (vehicle.mass - 15)",
                            "4.75 + 0.05 * (vehicle.mass - 15)",
                            "4.75 + 0.05 * (vehicle.mass - 15)"]
            },
            "models": { "thrust": { "type": "thrust", "reference_force": 1000.0,
                                    "propellant_flow": 1.0, "position": [-1.5, 0, 0],
                                    "exit_area": 0.01 } },
            "integrator": { "method": "dop853", "rtol": 1e-12, "atol": 1e-12 },
            "stop": "time >= 5"
        }
    })cfg";
}

} // namespace

TEST_CASE("jet damping and the shrinking inertia change a rotation as the exact solution says") {
    // With the mass flowing out at mdot through an exit of radius a at distance L, and the
    // inertia falling at mdot k, I(t) dw/dt = -mdot (c - k) w, so
    //   w(t) = w0 (I(t) / I0)^((c - k) / k),
    // with c = L^2 + a^2 / 4 for pitch and yaw, and a^2 / 2 for roll (the nozzle is on the axis).
    const double a2 = 0.01 / pi, L = 1.5;
    const double kt = 0.05, ka = 0.005, it0 = 5.0, ia0 = 0.1;
    auto expected = [](double w0, double i, double i0, double c, double k) {
        return w0 * std::pow(i / i0, (c - k) / k);
    };
    const double it = it0 - kt * 5.0, ia = ia0 - ka * 5.0;

    SUBCASE("pitch") {
        Simulation sim = Simulation::from_text(coasting_in_space("[0, 0.2, 0]"));
        REQUIRE(sim.run().finished());
        CHECK(sim.get("vehicle.mass") == doctest::Approx(15.0));
        const double q = vec(sim, "state.angular_velocity").y;
        CHECK(q == doctest::Approx(expected(0.2, it, it0, L * L + a2 / 4, kt)).epsilon(1e-10));
        // Damping all the same: the nozzle is far from the centre of mass.
        CHECK(q < 0.03);
    }
    SUBCASE("roll") {
        Simulation sim = Simulation::from_text(coasting_in_space("[0.3, 0, 0]"));
        REQUIRE(sim.run().finished());
        const double p = vec(sim, "state.angular_velocity").x;
        // The exit is narrow, so the falling inertia wins: the roll speeds up.
        CHECK(p == doctest::Approx(expected(0.3, ia, ia0, a2 / 2, ka)).epsilon(1e-10));
        CHECK(p > 0.3);
    }
    SUBCASE("both: the transverse rate precesses, but its size follows the same law") {
        Simulation sim = Simulation::from_text(coasting_in_space("[0.3, 0.2, 0]"));
        REQUIRE(sim.run().finished());
        const Vec3 w = vec(sim, "state.angular_velocity");
        CHECK(w.x == doctest::Approx(expected(0.3, ia, ia0, a2 / 2, ka)).epsilon(1e-10));
        CHECK(std::hypot(w.y, w.z) ==
              doctest::Approx(expected(0.2, it, it0, L * L + a2 / 4, kt)).epsilon(1e-10));
        CHECK(std::abs(w.z) > 0.01); // it did precess
    }
    SUBCASE("switched off, or in three degrees of freedom, nothing changes the rotation") {
        Simulation off = Simulation::from_text(
            coasting_in_space("[0.3, 0.2, 0]", R"({ "type": "6dof", "variable_mass": false })"));
        REQUIRE(off.run().finished());
        const Vec3 w = vec(off, "state.angular_velocity");
        // Without the terms the inertia changes but the rates are integrated as if it did not
        // change: I dw/dt = -w x I w, which keeps the roll rate and the transverse rate's size.
        CHECK(w.x == doctest::Approx(0.3).epsilon(1e-12));
        CHECK(std::hypot(w.y, w.z) == doctest::Approx(0.2).epsilon(1e-12));
        CHECK(norm(vec(off, "motion.variable_mass_moment")) == 0.0);

        Simulation three = Simulation::from_text(coasting_in_space("[0.3, 0.2, 0]", "\"3dof\""));
        REQUIRE(three.run().finished());
        CHECK(norm(vec(three, "motion.variable_mass_force")) == 0.0);
    }
}

TEST_CASE("the terms of the changing mass and the rates they use match their formulas") {
    // An off-axis nozzle pointing slightly sideways, a centre of mass that moves as the mass
    // falls, an inertia with a product of inertia, and a rotation about all three axes.
    Simulation sim = Simulation::from_text(R"cfg({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "initial_state": { "angular_velocity": { "inertial": [0.4, -0.3, 0.2] } },
            "vehicle": {
                "mass": { "initial": 30.0, "rate": "-thrust.mass_flow" },
                "center_of_mass": ["-1.0 + 0.02 * (vehicle.mass - 25)", 0.01, 0],
                "inertia": ["0.2 + 0.004 * vehicle.mass", 0, "-0.01 * sin(time)",
                            0, "6 + 0.05 * vehicle.mass", 0,
                            "-0.01 * sin(time)", 0, "6.1 + 0.05 * vehicle.mass"]
            },
            "models": { "thrust": { "type": "thrust", "reference_force": "2000 + 100 * time",
                                    "specific_impulse": 220, "position": [-2.0, 0.05, -0.02],
                                    "direction": [1, 0.02, 0], "exit_area": 0.008 } },
            "integrator": { "method": "dop853", "rtol": 1e-12, "atol": 1e-12 },
            "stop": "time >= 2"
        }
    })cfg");
    sim.advance_to(1.0);
    const double h = 1e-4;
    Simulation ahead = sim.clone();
    ahead.advance_to(1.0 + h);
    const Vec3 c = vec(sim, "vehicle.center_of_mass");
    const Vec3 c_rate = vec(sim, "vehicle.center_of_mass_rate");
    const Mat3 i_rate = mat(sim, "vehicle.inertia_rate");
    const double flow = sim.get("thrust.mass_flow");
    // Forward differences over a short step, good to about 1e-4 of the rates.
    const Vec3 c_fd = (vec(ahead, "vehicle.center_of_mass") - c) * (1.0 / h);
    CHECK(c_rate.x == doctest::Approx(c_fd.x).epsilon(1e-3));
    CHECK(c_rate.x == doctest::Approx(-0.02 * flow).epsilon(1e-12));
    const Mat3 i_fd = (mat(ahead, "vehicle.inertia") + mat(sim, "vehicle.inertia") * -1.0) * (1.0 / h);
    for (int r = 0; r < 3; ++r) {
        for (int k = 0; k < 3; ++k) {
            CAPTURE(r);
            CAPTURE(k);
            CHECK(i_rate(r, k) == doctest::Approx(i_fd(r, k)).epsilon(1e-3).scale(1e-6));
        }
    }
    CHECK(i_rate(0, 2) == doctest::Approx(-0.01 * std::cos(1.0)));

    // The terms, written out.
    const Vec3 w = vec(sim, "state.angular_velocity");
    const Vec3 s = Vec3{-2.0, 0.05, -0.02} - c;
    const Vec3 u = normalized(Vec3{1, 0.02, 0});
    const double a2 = 0.008 / pi;
    const Vec3 force_body = -2.0 * flow * cross(w, s);
    const Vec3 moment = (i_rate * w) * -1.0 - flow * cross(s, cross(w, s)) -
                        flow * (a2 / 4) * (w + dot(u, w) * u) + flow * cross(s, c_rate);
    const Vec3 m = vec(sim, "motion.variable_mass_moment");
    const Vec3 f = transpose_times(mat(sim, "body.c_int_body"), vec(sim, "motion.variable_mass_force"));
    for (int k = 0; k < 3; ++k) {
        CHECK(at(m, k) == doctest::Approx(at(moment, k)).epsilon(1e-12));
        CHECK(at(f, k) == doctest::Approx(at(force_body, k)).epsilon(1e-12));
    }
}

TEST_CASE("parts give the mass, the centre of mass and the inertia, and their rates") {
    const std::string config = R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "parts": {
                "structure": { "mass": 12.0, "center_of_mass": [-0.8, 0, 0],
                               "inertia": [0.05, 4.0, 4.0] },
                "grain": { "shape": "hollow_cylinder", "radius": 0.05, "length": 0.6,
                           "density": 1700, "position": [-1.5, 0, 0],
                           "mass": { "initial": 6.0, "rate": "-motor.mass_flow" } },
                "oxidiser": { "shape": "tank", "radius": 0.06, "density": 1200,
                              "position": [-1.0, 0, 0], "axis": [1, 0, 0],
                              "mass": { "initial": 4.0, "rate": "-0.4" } },
                "ballast": { "shape": "cylinder", "radius": 0.04, "length": 0.1,
                             "position": [0.2, 0.01, 0], "mass": 1.0 }
            } },
            "models": { "motor": { "type": "thrust", "reference_force": 1500,
                                   "propellant_flow": 0.6, "position": [-1.9, 0, 0] } },
            "integrator": { "method": "dop853", "rtol": 1e-12, "atol": 1e-12 },
            "stop": "time >= 4"
        }
    })";
    Simulation sim = Simulation::from_text(config);

    // At the start, by hand.
    const double r2 = 0.05 * 0.05, bore2 = r2 - 6.0 / (1700 * pi * 0.6);
    const double tank_h = 4.0 / (1200 * pi * 0.06 * 0.06);
    const Vec3 c_grain{-1.5, 0, 0}, c_tank{-1.0 + tank_h / 2, 0, 0}, c_ballast{0.2, 0.01, 0},
        c_structure{-0.8, 0, 0};
    const double m = 23.0;
    const Vec3 c = (12.0 * c_structure + 6.0 * c_grain + 4.0 * c_tank + 1.0 * c_ballast) * (1 / m);
    CHECK(sim.get("vehicle.mass") == doctest::Approx(m));
    CHECK(vec(sim, "vehicle.center_of_mass").x == doctest::Approx(c.x));
    CHECK(vec(sim, "vehicle.center_of_mass").y == doctest::Approx(c.y));
    CHECK(vec(sim, "vehicle.oxidiser.center_of_mass").x == doctest::Approx(c_tank.x));
    const Mat3 grain = mat(sim, "vehicle.grain.inertia");
    CHECK(grain(0, 0) == doctest::Approx(6.0 * (r2 + bore2) / 2));
    CHECK(grain(1, 1) == doctest::Approx(6.0 * ((r2 + bore2) / 4 + 0.36 / 12)));
    auto transverse = [&](double mk, const Vec3& ck, double own) {
        const Vec3 d = ck - c;
        return own + mk * (d.x * d.x + d.z * d.z);
    };
    const double iyy = transverse(12.0, c_structure, 4.0) +
                       transverse(6.0, c_grain, grain(1, 1)) +
                       transverse(4.0, c_tank, 4.0 * (3 * 0.0036 + tank_h * tank_h) / 12) +
                       transverse(1.0, c_ballast, 1.0 * (3 * 0.0016 + 0.01) / 12);
    CHECK(mat(sim, "vehicle.inertia")(1, 1) == doctest::Approx(iyy));
    // The ballast is off the axis, and with it the centre of mass: every part has a product
    // of inertia -m x y about the centre of mass.
    double ixy = 0.0;
    for (const auto& [mk, ck] : {std::pair{12.0, c_structure}, std::pair{6.0, c_grain},
                                 std::pair{4.0, c_tank}, std::pair{1.0, c_ballast}}) {
        ixy -= mk * (ck.x - c.x) * (ck.y - c.y);
    }
    CHECK(mat(sim, "vehicle.inertia")(0, 1) == doctest::Approx(ixy));

    // The rates, against differences along the flight.
    sim.advance_to(2.0);
    const double h = 1e-4;
    Simulation ahead = sim.clone();
    ahead.advance_to(2.0 + h);
    CHECK(sim.get("vehicle.grain.mass_rate") == doctest::Approx(-0.6));
    CHECK(sim.get("vehicle.oxidiser.mass_rate") == doctest::Approx(-0.4));
    const Vec3 c_fd = (vec(ahead, "vehicle.center_of_mass") - vec(sim, "vehicle.center_of_mass")) *
                      (1.0 / h);
    const Vec3 c_rate = vec(sim, "vehicle.center_of_mass_rate");
    for (int k = 0; k < 3; ++k) {
        CHECK(at(c_rate, k) == doctest::Approx(at(c_fd, k)).epsilon(1e-3).scale(1e-9));
    }
    const Mat3 i_fd =
        (mat(ahead, "vehicle.inertia") + mat(sim, "vehicle.inertia") * -1.0) * (1.0 / h);
    const Mat3 i_rate = mat(sim, "vehicle.inertia_rate");
    for (int r = 0; r < 3; ++r) {
        for (int k = 0; k < 3; ++k) {
            CAPTURE(r);
            CAPTURE(k);
            CHECK(i_rate(r, k) == doctest::Approx(i_fd(r, k)).epsilon(1e-3).scale(1e-7));
        }
    }
}

TEST_CASE("a phase drops a part") {
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "parts": {
                "upper": { "mass": 10.0, "center_of_mass": [0, 0, 0], "inertia": [0.1, 2, 2] },
                "booster": { "mass": 30.0, "center_of_mass": [-3, 0, 0], "inertia": [0.3, 8, 8] }
            } },
            "stop": "time >= 2"
        },
        "phases": [
            { "name": "boost", "until": "time >= 1" },
            { "name": "upper stage", "vehicle": { "parts": { "booster": null } } }
        ]
    })");
    CHECK(sim.get("vehicle.mass") == 40.0);
    CHECK(vec(sim, "vehicle.center_of_mass").x == doctest::Approx(-2.25));
    REQUIRE(sim.run().finished());
    CHECK(sim.get("vehicle.mass") == 10.0);
    CHECK(vec(sim, "vehicle.center_of_mass").x == doctest::Approx(0.0));
    CHECK(mat(sim, "vehicle.inertia")(1, 1) == doctest::Approx(2.0));
}

TEST_CASE("mistakes with parts and the changing mass give clear messages") {
    auto fails = [](const std::string& vehicle_or_more, const std::string& part_of_message) {
        const std::string text = R"({
            "format_version": 1,
            "run": { "central_body": "flat_earth" },
            "setup": {
                "motion": "6dof",
                "models": { "thrust": { "type": "thrust", "reference_force": 100,
                                        "propellant_flow": 0.1, "position": [-1, 0, 0] } },
                )" + vehicle_or_more + R"(,
                "stop": "time >= 1"
            }
        })";
        CAPTURE(vehicle_or_more);
        CHECK_THROWS_WITH((void)Simulation::from_text(text), doctest::Contains(part_of_message));
    };
    fails(R"("vehicle": { "mass": 3, "parts": { "a": { "mass": 1, "center_of_mass": [0, 0, 0] } } })",
          "follow from them");
    fails(R"("vehicle": { "parts": { "a": { "center_of_mass": [0, 0, 0] } } })",
          "needs its \"mass\"");
    fails(R"("vehicle": { "parts": { "a": { "mass": 1, "shape": "cone" } } })",
          "unknown shape \"cone\"");
    fails(R"("vehicle": { "parts": { "a": { "mass": 1, "shape": "tank", "radius": 0.1,
                                               "position": [0, 0, 0] } } })",
          "needs its \"density\"");
    fails(R"("vehicle": { "parts": { "a": { "mass": 1 } } })", "\"center_of_mass\"");
    // A centre of mass that depends on a computed variable has no known rate.
    const std::string computed =
        R"("vehicle": { "mass": { "initial": 5, "rate": "-thrust.mass_flow" },
                        "center_of_mass": ["-0.5 + 0.001 * geo.speed", 0, 0],
                        "inertia": [0.1, 1, 1] })";
    fails(computed, "\"variable_mass\": false");
    // Switched off, or without a nozzle position, the same vehicle flies.
    const std::string off = R"({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": { "type": "6dof", "variable_mass": false },
            "models": { "thrust": { "type": "thrust", "reference_force": 100,
                                    "propellant_flow": 0.1, "position": [-1, 0, 0] } },
            )" + computed + R"(,
            "stop": "time >= 1"
        }
    })";
    CHECK(Simulation::from_text(off).run().finished());
}
