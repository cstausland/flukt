// Milestone 11: general aerodynamics, air data for aircraft, and trim.

#include <flukt/flukt.hpp>
#include <flukt/models/physics.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double deg = std::numbers::pi / 180.0;

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// A body flying through still air over a flat Earth at the given angles, with coefficients
/// given by the caller.
json glider(double alpha, double beta) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 1000, "inertia": [1000, 2000, 2500], "reference_area": 10,
                         "center_of_mass": [-0.3, 0.02, 0.1] },
            "initial_state": { "position": { "local": { "altitude": 1000 } } },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "us1976" },
                "aerodynamics": { "type": "coefficients", "reference_span": 8,
                                  "reference_chord": 1.5, "reference_point": [0.2, 0, -0.1] }
            }
        }
    })json");
    // Velocity of 100 m/s in body axes at the given angles; the body level, heading north.
    const double u = 100.0 * std::cos(alpha) * std::cos(beta);
    const double v = 100.0 * std::sin(beta);
    const double w = 100.0 * std::sin(alpha) * std::cos(beta);
    c["setup"]["initial_state"]["velocity"]["ned"] = {u, v, w};
    c["setup"]["initial_state"]["attitude"]["euler"] = {{"yaw", 0}, {"pitch", 0}, {"roll", 0}};
    return c;
}

} // namespace

TEST_CASE("coefficients act along the axes they are given in") {
    const double alpha = 8 * deg, beta = -5 * deg;
    json c = glider(alpha, beta);
    json& aero = c["setup"]["models"]["aerodynamics"];
    aero["force_coefficients"] = {0.05, -0.1, 0.9};
    Simulation body = Simulation::from_config(c);
    const double q = body.get("aero.dynamic_pressure");
    const double qs = q * 10.0;
    CHECK(body.get("aero.alpha") == doctest::Approx(alpha).epsilon(1e-12));
    CHECK(body.get("aero.beta") == doctest::Approx(beta).epsilon(1e-12));
    const Vec3 fb = vec(body.get_values("aerodynamics.force_body"));
    CHECK(fb.x == doctest::Approx(0.05 * qs).epsilon(1e-12));
    CHECK(fb.y == doctest::Approx(-0.1 * qs).epsilon(1e-12));
    CHECK(fb.z == doctest::Approx(0.9 * qs).epsilon(1e-12));

    // Drag, side force and lift in wind axes: drag against the airflow, lift perpendicular to it
    // in the plane of symmetry, side force completing the frame.
    aero["force_axes"] = "wind";
    aero["force_coefficients"] = {0.04, 0.1, 0.8};
    Simulation wind = Simulation::from_config(c);
    const Vec3 f = vec(wind.get_values("aerodynamics.force_body"));
    const Vec3 air = vec(wind.get_values("aero.velocity_body")) / 100.0;
    const Vec3 lift_dir{std::sin(alpha), 0.0, -std::cos(alpha)};
    const Vec3 side_dir = cross(lift_dir, air) * -1.0; // y_w = z_w x x_w, z_w = -lift_dir
    CHECK(dot(f, air) == doctest::Approx(-0.04 * qs).epsilon(1e-12));
    CHECK(dot(f, lift_dir) == doctest::Approx(0.8 * qs).epsilon(1e-12));
    CHECK(dot(f, side_dir) == doctest::Approx(0.1 * qs).epsilon(1e-12));
    CHECK(norm(f) == doctest::Approx(std::sqrt(0.04 * 0.04 + 0.1 * 0.1 + 0.8 * 0.8) * qs));

    // Stability axes: drag along the projection of the airflow on the plane of symmetry, side
    // force along the body y axis.
    aero["force_axes"] = "stability";
    Simulation stab = Simulation::from_config(c);
    const Vec3 fs = vec(stab.get_values("aerodynamics.force_body"));
    const Vec3 xs{std::cos(alpha), 0.0, std::sin(alpha)};
    CHECK(dot(fs, xs) == doctest::Approx(-0.04 * qs).epsilon(1e-12));
    CHECK(fs.y == doctest::Approx(0.1 * qs).epsilon(1e-12));
    CHECK(dot(fs, lift_dir) == doctest::Approx(0.8 * qs).epsilon(1e-12));

    // The force in the integration frame is the body force turned by the attitude.
    const Vec3 fi = vec(stab.get_values("aerodynamics.force"));
    CHECK(norm(fi - fs) < 1e-9 * norm(fs)); // the body is aligned with north-east-down here
}

TEST_CASE("moment coefficients are about the reference point, on the span and the chord") {
    const double alpha = 6 * deg;
    json c = glider(alpha, 0.0);
    json& aero = c["setup"]["models"]["aerodynamics"];
    aero["force_coefficients"] = {-0.03, 0.02, -0.7};
    aero["moment_coefficients"] = {0.01, -0.05, 0.02};
    Simulation sim = Simulation::from_config(c);
    const double qs = sim.get("aero.dynamic_pressure") * 10.0;
    const Vec3 f = vec(sim.get_values("aerodynamics.force_body"));
    const Vec3 arm = Vec3{0.2, 0.0, -0.1} - Vec3{-0.3, 0.02, 0.1};
    const Vec3 expected = Vec3{0.01 * 8.0, -0.05 * 1.5, 0.02 * 8.0} * qs + cross(arm, f);
    const Vec3 m = vec(sim.get_values("aerodynamics.moment"));
    CHECK(norm(m - expected) < 1e-12 * norm(expected));

    // In stability axes, the rolling and yawing moments turn with the angle of attack.
    aero["moment_axes"] = "stability";
    Simulation stab = Simulation::from_config(c);
    const Vec3 ms = vec(stab.get_values("aerodynamics.moment")) - cross(arm, f);
    const double roll = 0.01 * 8.0 * qs, yaw = 0.02 * 8.0 * qs;
    CHECK(ms.x == doctest::Approx(roll * std::cos(alpha) - yaw * std::sin(alpha)).epsilon(1e-12));
    CHECK(ms.z == doctest::Approx(roll * std::sin(alpha) + yaw * std::cos(alpha)).epsilon(1e-12));
    CHECK(ms.y == doctest::Approx(-0.05 * 1.5 * qs).epsilon(1e-12));
}

TEST_CASE("equivalent and calibrated airspeeds") {
    // At sea level in the standard atmosphere all three airspeeds are the same, below and above
    // the speed of sound.
    const double a0 = std::sqrt(1.4 * us1976_gas_constant * 288.15);
    CHECK(us1976_sea_level_density == doctest::Approx(1.2250).epsilon(1e-4));
    for (double mach : {0.1, 0.5, 0.99, 1.0, 1.5, 3.0}) {
        CAPTURE(mach);
        CHECK(calibrated_airspeed(mach, 101325.0) == doctest::Approx(mach * a0).epsilon(1e-13));
    }
    // Elsewhere, the calibrated airspeed gives the same impact pressure at sea level.
    for (double mach : {0.3, 0.8, 1.2, 2.5}) {
        for (double p : {80000.0, 30000.0, 5000.0}) {
            CAPTURE(mach);
            CAPTURE(p);
            const double cas = calibrated_airspeed(mach, p);
            CHECK(impact_pressure(cas / a0, 101325.0) ==
                  doctest::Approx(impact_pressure(mach, p)).epsilon(1e-12));
            CHECK(cas < mach * a0); // lower air pressure: less impact pressure
        }
    }
    // The impact pressure is continuous at Mach 1.
    CHECK(impact_pressure(1.0 - 1e-12, 50000.0) ==
          doctest::Approx(impact_pressure(1.0, 50000.0)).epsilon(1e-10));

    // In a flight: the equivalent airspeed scales with the square root of the density.
    json c = glider(0.0, 0.0);
    Simulation sim = Simulation::from_config(c);
    const double rho = sim.get("atmosphere.density");
    CHECK(sim.get("aero.equivalent_airspeed") ==
          doctest::Approx(100.0 * std::sqrt(rho / us1976_sea_level_density)).epsilon(1e-14));
    CHECK(sim.get("aero.calibrated_airspeed") ==
          doctest::Approx(calibrated_airspeed(sim.get("aero.mach"), sim.get("atmosphere.pressure")))
              .epsilon(1e-14));
}

TEST_CASE("the rates of the airspeed and the aerodynamic angles match their changes") {
    // A tumbling, decelerating body in each integration frame. The rates take the wind as fixed
    // relative to the ground at the vehicle, which is exact in a constant wind over a flat
    // Earth; over the round Earth the wind's north-east-down axes turn as the body moves, which
    // the rates leave out (1e-5 of them in this wind), so the round Earth is flown in still air.
    for (const std::string frame : {"flat", "earth_inertial", "earth_fixed"}) {
        CAPTURE(frame);
        json c = json::parse(R"json({
            "format_version": 1,
            "setup": {
                "motion": "6dof",
                "vehicle": { "mass": 500, "inertia": [300, 900, 1000], "reference_area": 4,
                             "reference_length": 2 },
                "integrator": { "rtol": 1e-12, "atol": 1e-12 },
                "models": {
                    "gravity": { "type": "constant" },
                    "atmosphere": { "type": "us1976" },
                    "wind": { "type": "horizontal", "speed": 15, "from_direction": 1.0 },
                    "aerodynamics": { "type": "coefficients", "force_axes": "wind",
                                      "force_coefficients": ["0.05 + aero.alpha^2", "-0.5 * aero.beta", "4 * aero.alpha"],
                                      "moment_coefficients": ["-0.1 * aero.beta", "-0.6 * aero.alpha", "0.2 * aero.beta"] }
                }
            }
        })json");
        if (frame == "flat") {
            c["run"]["central_body"] = "flat_earth";
            c["setup"]["initial_state"]["position"]["local"] = {{"altitude", 3000}};
            c["setup"]["initial_state"]["velocity"]["ned"] = {150, 20, -10};
        } else {
            c["run"]["central_body"] = "earth";
            c["run"]["integration_frame"] = frame;
            c["setup"]["models"]["gravity"] = {{"type", "j2"}};
            c["setup"]["models"].erase("wind");
            c["setup"]["initial_state"]["position"]["geodetic"] = {
                {"latitude", 0.7}, {"longitude", 0.2}, {"altitude", 3000}};
            c["setup"]["initial_state"]["velocity"]["ned"] = {150, 20, -10};
        }
        c["setup"]["initial_state"]["attitude"]["euler"] = {
            {"yaw", 0.3}, {"pitch", 0.1}, {"roll", 0.2}};
        c["setup"]["initial_state"]["angular_velocity"]["inertial"] = {0.3, -0.2, 0.1};
        Simulation sim = Simulation::from_config(c);
        sim.advance_to(2.0);
        const double v_rate = sim.get("aero.airspeed_rate");
        const double a_rate = sim.get("aero.alpha_rate");
        const double b_rate = sim.get("aero.beta_rate");
        // Central differences of the values themselves.
        const double h = 2e-4;
        Simulation before = Simulation::from_config(c);
        before.advance_to(2.0 - h);
        Simulation after = Simulation::from_config(c);
        after.advance_to(2.0 + h);
        auto diff = [&](const char* name) {
            return (after.get(name) - before.get(name)) / (2 * h);
        };
        CHECK(v_rate == doctest::Approx(diff("aero.airspeed")).epsilon(1e-6));
        CHECK(a_rate == doctest::Approx(diff("aero.alpha")).epsilon(1e-6));
        CHECK(b_rate == doctest::Approx(diff("aero.beta")).epsilon(1e-6));
        CHECK(std::abs(a_rate) > 0.01); // the check is not trivial
    }
}

TEST_CASE("the rates of the air data need six degrees of freedom") {
    // Forces may depend on them (test_accelerations.cpp).
    json d = glider(0.05, 0.0);
    d["setup"].erase("motion");
    Simulation sim = Simulation::from_config(d);
    CHECK_THROWS_WITH((void)sim.get("aero.alpha_rate"), doctest::Contains("six-degree-of-freedom"));
}

namespace {

/// A made-up light aircraft in level flight at 60 m/s, with elevator, thrust and pitch to trim.
json light_aircraft(bool flat) {
    json c = json::parse(R"json({
        "format_version": 1,
        "setup": {
            "motion": "6dof",
            "variables": {
                "elevator": { "initial": 0.0 },
                "thrust": { "initial": 500.0 },
                "pitch0": { "initial": 0.0 },
                "q_hat": "body.angular_velocity_earth.y * 1.5 / (2 * aero.airspeed)",
                "lift": "0.3 + 5 * aero.alpha + 0.4 * elevator"
            },
            "vehicle": { "mass": 1000, "inertia": [1200, 1800, 2700], "reference_area": 16 },
            "models": {
                "atmosphere": { "type": "us1976" },
                "aerodynamics": {
                    "type": "coefficients", "force_axes": "stability",
                    "reference_span": 10, "reference_chord": 1.5,
                    "force_coefficients": ["0.03 + 0.05 * lift^2", 0, "lift"],
                    "moment_coefficients": [0, "0.05 - 0.8 * aero.alpha - 1.2 * elevator - 12 * q_hat", 0]
                },
                "engine": { "type": "force", "frame": "body", "components": ["thrust", 0, 0] }
            },
            "trim": {
                "adjust": ["elevator", "thrust", "pitch0"],
                "zero": ["aero.airspeed_rate", "aero.alpha_rate", "motion.angular_acceleration.y"]
            },
            "stop": "time >= 60"
        }
    })json");
    c["setup"]["initial_state"]["attitude"]["euler"] = {
        {"yaw", 0}, {"pitch", "pitch0"}, {"roll", 0}};
    c["setup"]["initial_state"]["velocity"]["ned"] = {60, 0, 0};
    if (flat) {
        c["run"]["central_body"] = "flat_earth";
        c["setup"]["models"]["gravity"] = {{"type", "constant"}};
        c["setup"]["initial_state"]["position"]["local"] = {{"altitude", 2000}};
    } else {
        c["run"]["central_body"] = "earth";
        c["setup"]["models"]["gravity"] = {{"type", "j2"}};
        c["setup"]["initial_state"]["position"]["geodetic"] = {
            {"latitude", 0.6}, {"longitude", 0.1}, {"altitude", 2000}};
    }
    return c;
}

} // namespace

TEST_CASE("trim finds elevator, thrust and pitch for level flight") {
    Simulation sim = Simulation::from_config(light_aircraft(true));
    // The values to make zero are zero at the start.
    CHECK(std::abs(sim.get("aero.airspeed_rate")) <= 1e-10);
    CHECK(std::abs(sim.get("aero.alpha_rate")) <= 1e-10);
    CHECK(std::abs(sim.get("motion.angular_acceleration.y")) <= 1e-10);
    // The pitch moment balances: 0.05 - 0.8 alpha - 1.2 elevator = 0, and in level flight the
    // pitch is the angle of attack.
    const double alpha = sim.get("aero.alpha");
    CHECK(sim.get("pitch0") == doctest::Approx(alpha).epsilon(1e-9));
    CHECK(0.05 - 0.8 * alpha - 1.2 * sim.get("elevator") ==
          doctest::Approx(0.0).scale(1.0).epsilon(1e-9));
    // In level flight lift is vertical and drag horizontal; the thrust, along the body axis,
    // balances the drag and carries a little of the weight.
    const double qs = sim.get("aero.dynamic_pressure") * 16.0;
    const double lift = sim.get("lift");
    const double weight = 1000.0 * norm(vec(sim.get_values("gravity.acceleration")));
    const double thrust = sim.get("thrust");
    CHECK(lift * qs + thrust * std::sin(alpha) == doctest::Approx(weight).epsilon(1e-9));
    CHECK(thrust * std::cos(alpha) ==
          doctest::Approx((0.03 + 0.05 * lift * lift) * qs).epsilon(1e-9));
    bool logged = false;
    for (const LogEntry& e : sim.events()) {
        logged = logged || e.text.starts_with("trim: elevator = ");
    }
    CHECK(logged);
    // Over a flat Earth the trimmed flight stays level and steady.
    const double h0 = sim.get("geo.altitude");
    REQUIRE(sim.run().finished());
    CHECK(std::abs(sim.get("geo.altitude") - h0) < 1e-4);
    CHECK(std::abs(sim.get("aero.airspeed") - 60.0) < 1e-6);
    MESSAGE("trimmed: elevator " << sim.get("elevator") << " rad, thrust " << sim.get("thrust")
                                 << " N, pitch " << sim.get("pitch0") << " rad");

    // Over the round, rotating Earth level flight is not exactly steady (the Earth curves away
    // and turns), but the trim holds it close.
    Simulation round = Simulation::from_config(light_aircraft(false));
    CHECK(std::abs(round.get("aero.alpha_rate")) <= 1e-10);
    const double r0 = round.get("geo.altitude");
    REQUIRE(round.run().finished());
    MESSAGE("over the round Earth after 60 s: altitude "
            << round.get("geo.altitude") - r0 << " m, airspeed "
            << round.get("aero.airspeed") - 60.0 << " m/s");
    CHECK(std::abs(round.get("geo.altitude") - r0) < 5.0);
}

TEST_CASE("trim reports what it cannot do") {
    json c = light_aircraft(true);
    c["setup"]["trim"]["zero"] = {"aero.airspeed_rate", "aero.alpha_rate"};
    CHECK_THROWS_WITH((void)Simulation::from_config(c),
                      doctest::Contains("as many of one as of the other"));
    c = light_aircraft(true);
    c["setup"]["trim"]["adjust"][1] = "aero.alpha";
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("stored variable"));
    c = light_aircraft(true);
    c["setup"]["trim"]["zero"][1] = "aero.alpha_rat";
    CHECK_THROWS_WITH((void)Simulation::from_config(c),
                      doctest::Contains("Did you mean 'aero.alpha_rate'"));
    c = light_aircraft(true);
    c["setup"].erase("motion");
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("six-degree-of-freedom"));
    // A variable that does not affect the values.
    c = light_aircraft(true);
    c["setup"]["variables"]["unused"] = {{"initial", 1.0}};
    c["setup"]["trim"]["adjust"][1] = "unused";
    Simulation sim = Simulation::from_config(c);
    CHECK(sim.status().failed());
    CHECK(sim.status().message.find("unused has no effect") != std::string::npos);
}
