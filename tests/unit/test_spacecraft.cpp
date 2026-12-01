// Milestone 25: reaction wheels, sunlight and the sun sensor, and flat plates.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

Mat3 mat(const std::vector<double>& v) {
    Mat3 m;
    for (std::size_t i = 0; i < 9; ++i) {
        m.m[i] = v[i];
    }
    return m;
}

/// A free body in space (a flat Earth without gravity), six degrees of freedom.
json free_body() {
    return json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 100, "inertia": [10, 12, 15] },
            "initial_state": { "position": { "local": { "altitude": 100000 } },
                               "velocity": { "ned": [0, 0, 0] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } },
                               "angular_velocity": { "inertial": [0, 0, 0] } },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
}

/// A spacecraft in low orbit at the September equinox of 2024, with sunlight; the Sun from an
/// extract of JPL's DE440, so that builds without ERFA have it too.
json in_orbit() {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "epoch": "2024-09-22T12:00:00Z",
                 "earth_orientation": "simple" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 100, "inertia": [10, 12, 15] },
            "initial_state": {
                "position": { "geodetic": { "latitude": 0.0, "longitude": 0.0, "altitude": 500000 } },
                "velocity": { "ned": [0, 7600, 0] },
                "attitude": { "inertial": { "yaw": 0, "pitch": 0, "roll": 0 } },
                "angular_velocity": { "inertial": [0, 0, 0] } },
            "models": { "gravity": { "type": "point_mass" },
                        "sunlight": { "type": "sunlight" } },
            "integrator": { "rtol": 1e-11, "atol": 1e-9 }
        }
    })json");
    c["run"]["ephemerides"] = std::string(FLUKT_TEST_DATA_DIR) + "/jpl/de440s_extract.bsp";
    return c;
}

} // namespace

TEST_CASE("a reaction wheel turns the body the other way, and keeps its limits") {
    json c = free_body();
    c["setup"]["vehicle"]["rotors"] = {
        {"wheel", {{"axis", {0, 0, 1}}, {"inertia", 0.02}, {"speed", "rw.speed"}}}};
    c["setup"]["models"]["rw"] = {{"type", "reaction_wheel"}, {"rotor", "wheel"},
                                  {"torque", 0.05},           {"max_torque", 0.03},
                                  {"max_speed", 300},         {"viscous_friction", 1e-5}};
    Simulation sim = Simulation::from_config(c);
    // The motor's torque, limited to 0.03 N m, spins the wheel up and the body back.
    CHECK(sim.get("rw.motor_torque") == doctest::Approx(0.03));
    CHECK(sim.get("motion.angular_acceleration.z") == doctest::Approx(-0.03 / 15.0).epsilon(1e-12));
    sim.advance_to(300.0);
    // Body and wheel together keep their angular momentum: zero.
    const double body = 15.0 * sim.get_values("state.angular_velocity")[2];
    CHECK(std::abs(body + 0.02 * sim.get("rw.speed")) <= 1e-10 * 0.02 * sim.get("rw.speed"));
    // At its top speed the motor can drive it no faster; friction slows it a little.
    CHECK(sim.get("rw.speed") <= 300.0 + 1e-6);
    CHECK(sim.get("rw.speed") > 299.0);
    CHECK(sim.get("rw.momentum") == doctest::Approx(0.02 * sim.get("rw.speed")));
}

TEST_CASE("sunlight: the Sun's direction, and a sun sensor that sees it in its field of view") {
    json c = in_orbit();
    // Where the Sun is in the body at the start, to point the sensor at it.
    const Vec3 sun = vec(Simulation::from_config(c).get_values("sunlight.direction_body"));
    c["setup"]["controllers"]["sun_sensor"] = {
        {"type", "sun_sensor"}, {"rate", 1}, {"boresight", {sun.x, sun.y, sun.z}}, {"field_of_view", 0.2}};
    Simulation sim = Simulation::from_config(c);
    const Vec3 e = vec(sim.get_values("sunlight.direction"));
    CHECK(norm(e) == doctest::Approx(1.0).epsilon(1e-14));
    CHECK(norm(mat(sim.get_values("body.c_int_body")) * vec(sim.get_values("sunlight.direction_body")) - e) <= 1e-15);
    CHECK(sim.get("sunlight.distance") == doctest::Approx(1.496e11).epsilon(0.01));
    CHECK(sim.get("sunlight.flux") == doctest::Approx(1361.0 * std::pow(149597870700.0 / sim.get("sunlight.distance"), 2)).epsilon(1e-12));
    // At the equinox at noon over longitude 0 the vehicle is between the Earth and the Sun.
    CHECK(sim.get("sunlight.illumination") == 1.0);
    const Vec3 seen = vec(sim.get_values("sun_sensor.direction"));
    CHECK(sim.get("sun_sensor.visible") == 1.0);
    CHECK(norm(seen - vec(sim.get_values("sunlight.direction_body"))) <= 1e-15);
    // Half an orbit later it is in the Earth's shadow, and the sensor sees nothing.
    sim.advance_to(2800.0);
    CHECK(sim.get("sunlight.illumination") == 0.0);
    CHECK(sim.get("sunlight.flux") == 0.0);
    CHECK(sim.get("sun_sensor.visible") == 0.0);
    // Looking the other way it does not see the Sun either.
    c["setup"]["controllers"]["sun_sensor"]["boresight"] = {-sun.x, -sun.y, -sun.z};
    Simulation away = Simulation::from_config(c);
    CHECK(away.get("sun_sensor.visible") == 0.0);
}

TEST_CASE("flat plates: drag on the area facing the flow, and the moment about the centre of mass") {
    json c = free_body();
    c["setup"]["initial_state"]["velocity"]["ned"] = {7000, 0, 0};
    c["setup"]["models"]["atmosphere"] = {{"type", "custom"}, {"density", 1e-11},
                                          {"pressure", 1e-6}, {"temperature", 1000}};
    // A plate facing forward, one at 60 degrees to the flow offset to the side, and one
    // facing backwards, which feels nothing.
    c["setup"]["models"]["plates"] = {
        {"type", "plates"},
        {"plates",
         {{{"area", 2.0}, {"normal", {1, 0, 0}}, {"position", {0.5, 0, 0}}, {"drag_coefficient", 2.2}},
          {{"area", 4.0}, {"normal", {0.5, std::sqrt(0.75), 0}}, {"position", {0, 2, 0}}, {"drag_coefficient", 2.0}},
          {{"area", 3.0}, {"normal", {-1, 0, 0}}, {"drag_coefficient", 2.2}}}}};
    Simulation sim = Simulation::from_config(c);
    const double q = 0.5 * 1e-11 * 7000.0 * 7000.0;
    const double fx = -q * (2.2 * 2.0 + 2.0 * 4.0 * 0.5);
    const Vec3 f = vec(sim.get_values("plates.drag_force_body"));
    CHECK(f.x == doctest::Approx(fx).epsilon(1e-14));
    CHECK(std::abs(f.y) + std::abs(f.z) <= 1e-25);
    // The side plate's drag, 2 m to the right, yaws the nose to the right.
    const Vec3 m = vec(sim.get_values("plates.moment"));
    CHECK(m.z == doctest::Approx(2.0 * q * 2.0 * 4.0 * 0.5).epsilon(1e-14));
}

TEST_CASE("flat plates: an array that turns to face the Sun") {
    json c = in_orbit();
    // One absorbing plate with its normal along the body z axis, turning about the body y
    // axis. Turned by 90 degrees it faces along x, by -90 degrees along -x: whichever is
    // towards the Sun here, which lies near the body's x axis.
    const Vec3 sun = vec(Simulation::from_config(c).get_values("sunlight.direction_body"));
    const double side = sun.x > 0.0 ? 1.0 : -1.0;
    c["setup"]["variables"]["array_angle"] = {{"initial", 0.0}};
    c["setup"]["models"]["array"] = {
        {"type", "plates"},
        {"plates", {{{"area", 5.0}, {"normal", {0, 0, 1}}}}},
        {"sunlight", "sunlight"},
        {"axis", {0, 1, 0}},
        {"angle", "array_angle"}};
    json facing = c;
    facing["setup"]["variables"]["array_angle"]["initial"] = side * std::numbers::pi / 2;
    Simulation edge_on = Simulation::from_config(c);
    Simulation face_on = Simulation::from_config(facing);
    const Vec3 e = vec(face_on.get_values("sunlight.direction_body"));
    const double pressure = face_on.get("sunlight.flux") / 299792458.0;
    const Vec3 f = vec(face_on.get_values("array.radiation_force_body"));
    const double cos_t = side * e.x; // the turned normal is (side, 0, 0)
    CHECK(norm(f - e * (-pressure * 5.0 * cos_t)) <= 1e-12 * norm(f));
    CHECK(cos_t > 0.9);
    CHECK(norm(vec(edge_on.get_values("array.radiation_force_body"))) < 0.05 * norm(f));
}

TEST_CASE("the Mars atmosphere: NASA Glenn's fit, held at its minimum temperature") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "mars" },
        "setup": {
            "vehicle": { "mass": 100 },
            "initial_state": { "position": { "geodetic": { "latitude": 0.3, "longitude": 1.0, "altitude": 0 } },
                               "velocity": { "ned": [0, 0, 0] } },
            "models": { "atmosphere": { "type": "mars" } }
        }
    })json");
    auto at = [&](double h) {
        c["setup"]["initial_state"]["position"]["geodetic"]["altitude"] = h;
        return Simulation::from_config(c);
    };
    for (double h : {0.0, 3000.0, 6999.0, 7001.0, 20000.0, 53000.0, 80000.0, 130000.0}) {
        CAPTURE(h);
        Simulation sim = at(h);
        const double celsius = h < 7000.0 ? -31.0 - 0.000998 * h : -23.4 - 0.00222 * h;
        const double t = std::max(celsius + 273.1, 130.0);
        const double p = 699.0 * std::exp(-0.00009 * h);
        CHECK(sim.get("atmosphere.temperature") == doctest::Approx(t).epsilon(1e-9));
        CHECK(sim.get("atmosphere.pressure") == doctest::Approx(p).epsilon(1e-9));
        // The fit's density, with p in kPa: p / (0.1921 (T + 273.1)).
        CHECK(sim.get("atmosphere.density") == doctest::Approx(p / 1000.0 / (0.1921 * t)).epsilon(1e-9));
        CHECK(sim.get("atmosphere.speed_of_sound") == doctest::Approx(std::sqrt(1.29 * 192.1 * t)).epsilon(1e-12));
    }
    // About 0.015 kg/m^3 at the surface, as on Mars.
    CHECK(at(0.0).get("atmosphere.density") == doctest::Approx(0.0150).epsilon(0.02));
    c["run"]["central_body"] = "earth";
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("air of Mars"));
}

TEST_CASE("stagnation heating: Sutton and Graves's heat flux, and the heat load") {
    json c = free_body();
    c["setup"]["initial_state"]["velocity"]["ned"] = {6000, 0, 0};
    c["setup"]["models"]["atmosphere"] = {{"type", "custom"}, {"density", 2e-4},
                                          {"pressure", 10.0}, {"temperature", 200}};
    c["setup"]["models"]["heating"] = {{"type", "stagnation_heating"}, {"nose_radius", 0.5}};
    Simulation sim = Simulation::from_config(c);
    const double q = 1.7415e-4 * std::sqrt(2e-4 / 0.5) * 6000.0 * 6000.0 * 6000.0;
    CHECK(sim.get("heating.heat_flux") == doctest::Approx(q).epsilon(1e-14));
    // In empty space at constant speed (no drag model), the load grows as q t.
    sim.advance_to(10.0);
    CHECK(sim.get("heating.heat_load") == doctest::Approx(10.0 * q).epsilon(1e-12));
    // Without an atmosphere there is nothing to heat the nose.
    c["setup"]["models"].erase("atmosphere");
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("atmosphere"));
}
