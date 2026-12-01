// Milestone 5: six degrees of freedom against theory.

#include <flukt/flukt.hpp>
#include <flukt/math/quat.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <vector>

using namespace flukt;

namespace {

Vec3 vec(const Simulation& sim, const char* name) {
    const std::vector<double> v = sim.get_values(name);
    return {v[0], v[1], v[2]};
}

} // namespace

TEST_CASE("torque-free rotation of an axisymmetric body precesses at the theoretical rate") {
    // I = diag(Ix, It, It): the transverse rate turns at (It - Ix) / It * p in the body frame.
    const double ix = 0.5, it = 2.0, p = 3.0, q0 = 0.4;
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "attitude": { "euler": { "yaw": 0.3, "pitch": 0.2, "roll": 0.1 } },
                               "angular_velocity": { "inertial": [3.0, 0.4, 0.0] } },
            "vehicle": { "inertia": [0.5, 2.0, 2.0] },
            "motion": "6dof",
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
    const double lambda = (it - ix) / it * p;
    const Vec3 h0 =
        to_matrix(Quat::load(sim.get_values("state.attitude").data())) * Vec3{ix * p, it * q0, 0.0};
    for (double t : {0.5, 2.0, 7.3, 20.0}) {
        sim.advance_to(t);
        const Vec3 w = vec(sim, "state.angular_velocity");
        CHECK(w.x == doctest::Approx(p).epsilon(1e-12));
        CHECK(w.y == doctest::Approx(q0 * std::cos(lambda * t)).epsilon(1e-9).scale(1));
        CHECK(w.z == doctest::Approx(-q0 * std::sin(lambda * t)).epsilon(1e-9).scale(1));
        // Angular momentum is constant in inertial space.
        const Quat q = Quat::load(sim.get_values("state.attitude").data());
        const Vec3 h = to_matrix(q) * Vec3{ix * w.x, it * w.y, it * w.z};
        CHECK(norm(h - h0) < 1e-9);
        CHECK(norm(q) == doctest::Approx(1.0).epsilon(1e-14));
    }
}

TEST_CASE("an asymmetric tumbling body keeps its energy and angular momentum") {
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "angular_velocity": { "inertial": [0.17, 0.35, 0.52] } },
            "vehicle": { "inertia": [0.0026, 0.0084, 0.0098] },
            "motion": "6dof",
            "integrator": { "rtol": 1e-11, "atol": 1e-12 }
        }
    })json");
    const Mat3 inertia{0.0026, 0, 0, 0, 0.0084, 0, 0, 0, 0.0098};
    auto energy_and_momentum = [&] {
        const Vec3 w = vec(sim, "state.angular_velocity");
        const Quat q = Quat::load(sim.get_values("state.attitude").data());
        return std::pair{0.5 * dot(w, inertia * w), to_matrix(q) * (inertia * w)};
    };
    const auto [e0, h0] = energy_and_momentum();
    sim.advance_to(60.0);
    const auto [e1, h1] = energy_and_momentum();
    CHECK(e1 == doctest::Approx(e0).epsilon(1e-9));
    CHECK(norm(h1 - h0) < 1e-9 * norm(h0));
}

TEST_CASE("a statically stable body oscillates at the weathercock frequency") {
    // Centre of pressure 0.5 m behind the centre of mass; normal force slope 10 per radian.
    // omega^2 = q S CN_alpha d / I = 6000 * 0.01 * 10 * 0.5 / 3 = 100.
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "velocity": { "ned": [100, 0, 0] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } },
                               "angular_velocity": { "earth": [0, 0.01, 0] } },
            "vehicle": { "mass": 1e9, "inertia": [1, 3, 3], "reference_area": 0.01, "reference_length": 0.1 },
            "models": {
                "atmosphere": { "type": "custom", "density": 1.2, "pressure": 101325, "temperature": 288.15 },
                "aerodynamics": { "type": "axisymmetric", "ca": 0, "cn": "10 * sin(aero.alpha_total)",
                          "reference_point": [-0.5, 0, 0] }
            },
            "motion": "6dof",
            "integrator": { "rtol": 1e-11, "atol": 1e-12 }
        }
    })json");
    const double wn = 10.0, amplitude = 0.01 / wn;
    for (double t : {0.1, 0.3, 1.0, 2.5}) {
        sim.advance_to(t);
        CAPTURE(t);
        CHECK(sim.get("body.pitch") ==
              doctest::Approx(amplitude * std::sin(wn * t)).epsilon(1e-4).scale(1e-3));
        CHECK(sim.get("aero.alpha") ==
              doctest::Approx(sim.get("body.pitch")).epsilon(1e-6).scale(1e-3));
    }
}

TEST_CASE("off-axis thrust behind the centre of mass gives the expected moment") {
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "vehicle": { "mass": 10, "inertia": [1, 4, 4], "center_of_mass": [0.2, 0, 0] },
            "models": { "thrust": { "type": "thrust", "reference_force": 100,
                                    "direction": [1, 0, 0.1], "position": [-0.8, 0, 0] } },
            "motion": "6dof"
        }
    })json");
    // F = 100 (1, 0, 0.1) / |(1, 0, 0.1)|, acting 1 m behind the centre of mass.
    const double fz = 100 * 0.1 / std::sqrt(1.01);
    CHECK(sim.get("thrust.moment.y") == doctest::Approx(fz));
    CHECK(sim.get("motion.angular_acceleration.y") == doctest::Approx(fz / 4));
    // In north-east-down the body x axis is north, so the force points north and down.
    CHECK(sim.get("thrust.force.z") == doctest::Approx(fz));
}

TEST_CASE("leaving the rail, a 6-DOF flight starts along the rail and without rotation") {
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_inertial" },
        "setup": {
            "initial_state": { "position": { "geodetic": { "latitude": 1.0, "longitude": 0.2, "altitude": 0 } },
                               "attitude": { "launch": { "azimuth": 0.8, "elevation": 1.3 } } },
            "vehicle": { "mass": 20, "inertia": [0.1, 5, 5] },
            "models": { "gravity": { "type": "j2" }, "thrust": { "type": "thrust", "reference_force": 2000 } }
        },
        "phases": [
            { "name": "rail", "motion": "rail", "until": "launch.slant_range >= 5" },
            { "name": "flight", "motion": "6dof", "until": "phase.time >= 0.001" }
        ]
    })json");
    sim.advance_to(1e-9);
    sim.run();
    REQUIRE(sim.phase() == "flight");
    CHECK(sim.get("body.yaw") == doctest::Approx(0.8).epsilon(1e-6));
    CHECK(sim.get("body.pitch") == doctest::Approx(1.3).epsilon(1e-6));
    CHECK(norm(vec(sim, "body.angular_velocity_earth")) < 1e-9);
}

TEST_CASE("wind: the air-relative velocity, and a falling body drifts with the wind") {
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": { "position": { "local": { "altitude": 20000 } } },
            "vehicle": { "mass": 1, "reference_area": 0.05 },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "custom", "density": 1.2, "pressure": 101325, "temperature": 288.15 },
                "wind": { "type": "horizontal", "speed": 10, "from_direction": 4.71238898038469 },
                "drag": { "type": "drag_only", "cd": 1.0 }
            }
        }
    })json");
    // From the west, so the air moves east at 10 m/s; the body at rest sees air from the east.
    CHECK(sim.get("aero.airspeed") == doctest::Approx(10.0));
    CHECK(sim.get("aero.velocity.y") == doctest::Approx(-10.0));
    sim.advance_to(120.0);
    CHECK(sim.get("geo.velocity_ned.y") == doctest::Approx(10.0).epsilon(1e-6));
}

TEST_CASE("Euler angles and aerodynamic angles follow the conventions") {
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_fixed" },
        "setup": {
            "initial_state": { "position": { "geodetic": { "latitude": 0.6, "longitude": -1.2, "altitude": 1000 } },
                               "velocity": { "ned": [100, 0, 0] },
                               "attitude": { "euler": { "yaw": 0.0, "pitch": 0.1, "roll": 0.0 } } },
            "vehicle": { "inertia": [1, 1, 1] },
            "models": { "atmosphere": { "type": "us1976" } },
            "motion": "6dof"
        }
    })json");
    CHECK(sim.get("body.yaw") == doctest::Approx(0.0).scale(1));
    CHECK(sim.get("body.pitch") == doctest::Approx(0.1));
    CHECK(sim.get("body.roll") == doctest::Approx(0.0).scale(1));
    // Flying level with the nose 0.1 rad up: the air comes from below the nose.
    CHECK(sim.get("aero.alpha") == doctest::Approx(0.1));
    CHECK(sim.get("aero.beta") == doctest::Approx(0.0).scale(1));
    CHECK(sim.get("aero.alpha_total") == doctest::Approx(0.1));
    CHECK(sim.get("aero.roll_angle") == doctest::Approx(0.0).scale(1));
}

TEST_CASE("six degrees of freedom need the inertia") {
    CHECK_THROWS_WITH(
        (void)Simulation::from_text(R"json({"format_version": 1, "run": {"central_body": "flat_earth"},
                                                "setup": {"motion": "6dof"}})json"),
        doctest::Contains("is needed by the rotational equations of motion, but it is not set. Set "
                          "\"inertia\" under \"vehicle\""));
    CHECK_THROWS_WITH(
        (void)Simulation::from_text(R"json({"format_version": 1, "run": {"central_body": "flat_earth"},
                                                "setup": {"motion": "6dof", "vehicle": {"inertia": [1, 2]}}})json"),
        doctest::Contains("three principal moments"));
}

TEST_CASE("phases switch between six and three degrees of freedom, each with its own integrator") {
    // A body thrown with its nose off the airflow and turning: it oscillates in the first phase,
    // points along the airflow in the second (3-DOF, fixed steps of 0.25 s with RK4), and in the
    // third integrates its rotation again, adaptively, from the attitude it had.
    Simulation sim = Simulation::from_text(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "initial_state": {
                "position": { "local": { "altitude": 100 } },
                "velocity": { "launch": { "speed": 200, "azimuth": 0, "elevation": 1.2 } },
                "attitude": { "euler": { "yaw": 0, "pitch": 1.0, "roll": 0 } },
                "angular_velocity": { "inertial": [0, 0.5, 0] }
            },
            "vehicle": { "mass": 20, "inertia": [0.05, 3, 3], "reference_area": 0.01,
                         "reference_length": 0.11, "center_of_mass": [-0.6, 0, 0] },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "us1976" },
                "aerodynamics": { "type": "axisymmetric", "ca": 0.4, "cn": "10 * sin(aero.alpha_total)",
                                  "reference_point": [-0.9, 0, 0], "cmq": -20 }
            },
            "integrator": { "rtol": 1e-10, "atol": 1e-10 }
        },
        "phases": [
            { "name": "oscillating", "motion": "6dof", "until": "time >= 2" },
            { "name": "pointing", "motion": "3dof", "until": "time >= 4",
              "integrator": { "method": "rk4", "step": 0.25 } },
            { "name": "oscillating again", "motion": "6dof", "until": "time >= 6" }
        ]
    })json");
    sim.advance_to(1.0);
    CHECK(sim.get("aero.alpha_total") > 0.01); // off the airflow
    sim.advance_to(2.0);
    const long long steps_before = sim.statistics().steps;
    sim.advance_to(2.5);
    CHECK(sim.phase() == "pointing");
    CHECK(sim.get("aero.alpha_total") < 1e-12); // along the airflow
    // The rotation is not integrated in 3-DOF: its states hold.
    const std::vector<double> q = sim.get_values("state.attitude");
    const std::vector<double> w = sim.get_values("state.angular_velocity");
    sim.advance_to(3.75); // on the grid of fixed steps; advance_to stops exactly where asked
    CHECK(sim.get_values("state.attitude") == q);
    CHECK(sim.get_values("state.angular_velocity") == w);
    sim.advance_to(4.0);
    // Eight fixed steps of 0.25 s took the pointing phase from 2 to 4 s.
    CHECK(sim.statistics().steps - steps_before == 8);
    // Back in 6-DOF: the attitude the rule gave, without rotation relative to the ground.
    CHECK(sim.phase() == "oscillating again");
    CHECK(sim.get("aero.alpha_total") < 1e-9);
    CHECK(norm(vec(sim, "body.angular_velocity_earth")) < 1e-12);
    REQUIRE(sim.run().finished());
    CHECK(sim.time() == doctest::Approx(6.0));
    // The adaptive integrator is back: far fewer steps than fixed steps of 0.25 s would need
    // at this accuracy, and the body's own rotation is integrated again.
    CHECK(norm(vec(sim, "body.angular_velocity_earth")) > 1e-6);
}
