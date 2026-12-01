// Milestone 24: the Magnus effect, propellers and parachutes.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double pi = std::numbers::pi;
constexpr double g = 9.81;

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// A body over a flat Earth in air of constant density 1.2, six degrees of freedom, without
/// gravity unless added.
json in_air() {
    return json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 20, "inertia": [0.5, 4, 4], "reference_area": 0.01,
                         "reference_length": 0.1 },
            "initial_state": { "position": { "local": { "altitude": 1000 } },
                               "velocity": { "ned": [0, 0, 0] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "models": {
                "atmosphere": { "type": "custom", "density": 1.2, "pressure": 101325,
                                "temperature": 288.15 }
            },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
}

} // namespace

TEST_CASE("the Magnus force and moment of a spinning body at an angle of attack") {
    json c = in_air();
    c["setup"]["initial_state"]["velocity"]["ned"] = {300, 0, 20};
    c["setup"]["initial_state"]["angular_velocity"]["inertial"] = {1500, 0, 0};
    c["setup"]["models"]["aerodynamics"] = {{"type", "axisymmetric"}, {"ca", 0.3},
                                            {"cn", 0.0},             {"cyp", 0.4},
                                            {"cnp", 0.25}};
    Simulation sim = Simulation::from_config(c);
    const double speed = std::hypot(300.0, 20.0);
    const double qs = 0.5 * 1.2 * speed * speed * 0.01;
    const double spin = 1500.0 * 0.1 / (2.0 * speed);
    // The crossflow is along +z, so the force is along x x z = -y and the moment about -z.
    const Vec3 f = vec(sim.get_values("aerodynamics.force_body"));
    const Vec3 m = vec(sim.get_values("aerodynamics.moment"));
    CHECK(f.y == doctest::Approx(-qs * 0.4 * spin).epsilon(1e-13));
    CHECK(f.x == doctest::Approx(-qs * 0.3).epsilon(1e-13));
    CHECK(std::abs(f.z) <= 1e-12);
    CHECK(m.z == doctest::Approx(-qs * 0.1 * 0.25 * spin).epsilon(1e-13));
    CHECK(std::abs(m.y) <= 1e-12);
    // Spinning the other way reverses them.
    c["setup"]["initial_state"]["angular_velocity"]["inertial"] = {-1500, 0, 0};
    Simulation other = Simulation::from_config(c);
    CHECK(other.get_values("aerodynamics.force_body")[1] == doctest::Approx(-f.y).epsilon(1e-13));
}

TEST_CASE("a propeller's thrust, torque and advance ratio") {
    json c = in_air();
    c["setup"]["vehicle"]["rotors"] = {
        {"prop", {{"axis", {1, 0, 0}}, {"inertia", 0.3}, {"speed", 200}, {"diameter", 2},
                  {"position", {2, 0, 0.5}}}}};
    c["setup"]["models"]["prop_aero"] = {{"type", "propeller"}, {"rotor", "prop"},
                                         {"thrust_coefficient", "0.1 - 0.12 * vehicle.prop.advance_ratio"},
                                         {"power_coefficient", 0.05}};
    c["setup"]["initial_state"]["velocity"]["ned"] = {30, 0, 0};
    Simulation sim = Simulation::from_config(c);
    const double n = 200 / (2 * pi);
    const double j = 30 / (n * 2);
    CHECK(sim.get("vehicle.prop.advance_ratio") == doctest::Approx(j).epsilon(1e-14));
    const double thrust = (0.1 - 0.12 * j) * 1.2 * n * n * 16;
    const double power = 0.05 * 1.2 * n * n * n * 32;
    const double torque = power / (2 * pi * n);
    CHECK(sim.get("prop_aero.thrust") == doctest::Approx(thrust).epsilon(1e-14));
    CHECK(sim.get("prop_aero.torque") == doctest::Approx(torque).epsilon(1e-14));
    CHECK(sim.get("prop_aero.efficiency") == doctest::Approx(j * (0.1 - 0.12 * j) / 0.05).epsilon(1e-14));
    const Vec3 m = vec(sim.get_values("prop_aero.moment"));
    // The thrust 0.5 m below the centre of mass pitches the nose up; the air's torque rolls
    // the body against the propeller's turning.
    CHECK(m.x == doctest::Approx(-torque).epsilon(1e-14));
    CHECK(m.y == doctest::Approx(0.5 * thrust).epsilon(1e-14));
    CHECK(sim.get("motion.acceleration.x") == doctest::Approx(thrust / 20).epsilon(1e-14));
    // Without a diameter there is no propeller.
    c["setup"]["vehicle"]["rotors"]["prop"].erase("diameter");
    c["setup"]["models"]["prop_aero"]["thrust_coefficient"] = 0.1;
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("\"diameter\""));
}

TEST_CASE("an engine spinning up a propeller rolls the vehicle the other way") {
    // The engine's torque Q_e is inside the vehicle: it spins the rotor up, and the airframe
    // turns back with Q_e / I_x, whatever the air's torque on the propeller.
    json c = in_air();
    c["setup"]["vehicle"]["rotors"] = {
        {"prop", {{"axis", {1, 0, 0}}, {"inertia", 0.3}, {"diameter", 2},
                  {"position", {2, 0, 0}},
                  {"speed", {{"initial", 100}, {"rate", "(400 - prop_aero.torque) / 0.3"}}}}}};
    c["setup"]["models"]["prop_aero"] = {{"type", "propeller"}, {"rotor", "prop"},
                                         {"thrust_coefficient", 0.1}, {"power_coefficient", 0.05}};
    Simulation sim = Simulation::from_config(c);
    CHECK(sim.get("motion.angular_acceleration.x") == doctest::Approx(-400.0 / 0.5).epsilon(1e-13));
    CHECK(sim.get("vehicle.prop.speed_rate") > 0.0);
}

TEST_CASE("a parachute fills in its reefed stages") {
    json c = in_air();
    c["setup"]["models"]["chute"] = {
        {"type", "parachute"}, {"drag_area", 10}, {"fill_time", 2}, {"inflation_exponent", 2},
        {"reefing", {{{"drag_area", 2}, {"until", 3}, {"fill_time", 1}}}}};
    c["setup"]["initial_state"]["velocity"]["ned"] = {0, 0, 1e-3};
    Simulation sim = Simulation::from_config(c);
    const std::pair<double, double> expected[] = {
        {0.5, 2 * 0.25}, {2.0, 2.0}, {4.0, 2 + 8 * 0.25}, {6.0, 10.0}};
    for (const auto& point : expected) {
        const double t = point.first, area = point.second; // not bound: Clang 14 cannot CAPTURE those
        CAPTURE(t);
        sim.advance_to(t);
        CHECK(sim.get("chute.effective_drag_area") == doctest::Approx(area).epsilon(1e-12));
        CHECK(sim.get("chute.time_open") == doctest::Approx(t).epsilon(1e-12));
    }
}

TEST_CASE("a parachute's opening, with the air it carries, against an independent integration") {
    // A 20 kg body falling at 50 m/s when the canopy deploys: (m + m_a) v' = m g - rho v^2 CdS / 2
    // - m_a' v, with CdS = 8 (t / 1.5)^2 while it fills and m_a = k rho CdS^(3/2).
    const double m = 20.0, rho = 1.2, cds = 8.0, fill = 1.5, k = 0.4;
    json c = in_air();
    c["setup"]["models"]["gravity"] = {{"type", "constant"}, {"g", g}};
    c["setup"]["models"]["chute"] = {{"type", "parachute"}, {"drag_area", cds}, {"fill_time", fill},
                                     {"added_mass_coefficient", k}};
    c["setup"]["initial_state"]["velocity"]["ned"] = {0, 0, 50};
    c["setup"]["initial_state"]["attitude"]["euler"]["pitch"] = -pi / 2; // falling nose first
    // While the canopy fills (to t = fill), and after: integrated as two segments, so that no
    // step straddles the jump in the rate of the added mass.
    auto accel = [&](double t, double v, bool filling) {
        const double x = filling ? t / fill : 1.0;
        const double a = cds * x * x;
        const double a_rate = filling ? cds * 2 * x / fill : 0.0;
        const double ma = k * rho * a * std::sqrt(a);
        const double ma_rate = 1.5 * k * rho * std::sqrt(a) * a_rate;
        return (m * g - 0.5 * rho * v * v * a - ma_rate * v) / (m + ma);
    };
    auto integrate = [&](double v, double from, double to, bool filling) {
        const int steps = 150000;
        const double dt = (to - from) / steps;
        for (int i = 0; i < steps; ++i) {
            const double t = from + i * dt;
            const double k1 = accel(t, v, filling), k2 = accel(t + dt / 2, v + dt / 2 * k1, filling);
            const double k3 = accel(t + dt / 2, v + dt / 2 * k2, filling);
            const double k4 = accel(t + dt, v + dt * k3, filling);
            v += dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        }
        return v;
    };
    const double peak = integrate(50.0, 0.0, fill, true);
    const double v = integrate(peak, fill, 3.0, false);
    Simulation sim = Simulation::from_config(c);
    sim.advance_to(fill);
    CHECK(sim.get_values("state.velocity")[2] == doctest::Approx(peak).epsilon(1e-9));
    sim.advance_to(3.0);
    MESSAGE("parachute opening: " << sim.get_values("state.velocity")[2] << " m/s against " << v
                                  << " after 3 s");
    CHECK(sim.get_values("state.velocity")[2] == doctest::Approx(v).epsilon(1e-9));
    // Later it falls at its terminal speed, sqrt(2 m g / (rho CdS)).
    sim.advance_to(30.0);
    CHECK(sim.get_values("state.velocity")[2] ==
          doctest::Approx(std::sqrt(2 * m * g / (rho * cds))).epsilon(1e-9));
}
