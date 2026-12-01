// Milestone 24: contact with the ground, through landing gear and skids.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <iomanip>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double g = 9.81;

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// A box of 1000 kg on four contact points 1 m ahead, behind and to each side of its centre of
/// mass and 0.5 m below it, over a flat Earth; its centre of mass `height` above the ground.
json box(const std::string& kind, double height, double speed = 0.0) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 1000, "inertia": [500, 800, 1000] },
            "initial_state": { "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "models": { "gravity": { "type": "constant", "g": 9.81 } },
            "integrator": { "rtol": 1e-10, "atol": 1e-10 }
        }
    })json");
    c["setup"]["initial_state"]["position"]["local"]["altitude"] = height;
    c["setup"]["initial_state"]["velocity"]["ned"] = {speed, 0, 0};
    const double corners[4][2] = {{1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
    for (int i = 0; i < 4; ++i) {
        json leg = {{"type", "landing_gear"},
                    {"kind", kind},
                    {"position", {corners[i][0], corners[i][1], 0.5}},
                    {"stiffness", 1e5},
                    {"damping", 1e4}};
        c["setup"]["models"]["leg" + std::to_string(i)] = leg;
    }
    return c;
}

void set_all(json& c, const std::string& key, const json& value) {
    for (int i = 0; i < 4; ++i) {
        c["setup"]["models"]["leg" + std::to_string(i)][key] = value;
    }
}

/// A sloped flat Earth: the ground rises 0.1 m per metre north.
void slope(json& c) {
    c["run"]["terrain"] = {{"table", {{"axes", {{-1000, 1000}, {-1000, 1000}}},
                                      {"values", {-100, -100, 100, 100}}}},
                           {"inputs", {"geo.north", "geo.east"}}};
}

} // namespace

TEST_CASE("ground contact: a box comes to rest on its legs under its weight") {
    Simulation sim = Simulation::from_config(box("skid", 0.55));
    sim.advance_to(10.0);
    // Each leg carries a quarter of the weight on its spring.
    for (int i = 0; i < 4; ++i) {
        const std::string leg = "leg" + std::to_string(i);
        CHECK(sim.get(leg + ".compression") == doctest::Approx(1000 * g / 4e5).epsilon(1e-9));
        CHECK(sim.get(leg + ".normal_force") == doctest::Approx(1000 * g / 4).epsilon(1e-9));
    }
    CHECK(norm(vec(sim.get_values("state.velocity"))) <= 1e-9);
    CHECK(std::abs(sim.get("geo.north")) + std::abs(sim.get("geo.east")) <= 1e-12);
}

TEST_CASE("ground contact: friction holds a box on a slope, and lets it slide when too low") {
    const double theta = std::atan(0.1);
    // Friction 0.5 against a slope of 0.1: it stays where it settled.
    json c = box("skid", 0.6);
    slope(c);
    set_all(c, "friction", 0.5);
    Simulation sim = Simulation::from_config(c);
    sim.advance_to(10.0);
    const Vec3 settled = vec(sim.get_values("state.position"));
    sim.advance_to(30.0);
    MESSAGE("slope held by friction: moved " << norm(vec(sim.get_values("state.position")) - settled)
                                             << " m from 10 to 30 s");
    CHECK(norm(vec(sim.get_values("state.position")) - settled) <= 1e-9);
    // Along the slope, but for the load the friction moves from the front legs to the back.
    CHECK(std::abs(sim.get("body.pitch") - theta) < 2e-3);
    // Friction 0.05: it slides down at g (sin theta - mu cos theta).
    set_all(c, "friction", 0.05);
    Simulation sliding = Simulation::from_config(c);
    sliding.advance_to(10.0);
    const Vec3 a = vec(sliding.get_values("motion.acceleration"));
    const Vec3 down_slope{-std::cos(theta), 0.0, std::sin(theta)};
    CHECK(dot(a, down_slope) == doctest::Approx(g * (std::sin(theta) - 0.05 * std::cos(theta))).epsilon(1e-9));
    CHECK(norm(a - down_slope * dot(a, down_slope)) <= 1e-6);
}

TEST_CASE("ground contact: wheels roll with their rolling friction and stop with their brakes") {
    json c = box("wheel", 0.5 - 1000 * g / 4e5, 10.0);
    Simulation rolling = Simulation::from_config(c);
    rolling.advance_to(2.0);
    CHECK(rolling.get("motion.acceleration.x") == doctest::Approx(-0.02 * g).epsilon(1e-9));
    CHECK(rolling.get("leg0.rolling_speed") == doctest::Approx(10.0 - 0.02 * g * 2.0).epsilon(1e-6));
    set_all(c, "brake", 1.0);
    set_all(c, "friction", 0.6);
    Simulation braking = Simulation::from_config(c);
    braking.advance_to(1.0);
    CHECK(braking.get("motion.acceleration.x") == doctest::Approx(-0.6 * g).epsilon(1e-6));
    braking.advance_to(3.0);
    // Stopped after 10 / (0.6 g) = 1.7 s, and held there by the brakes.
    CHECK(std::abs(braking.get_values("state.velocity")[0]) <= 1e-6);
    const double stopped = braking.get("geo.north");
    CHECK(stopped == doctest::Approx(100.0 / (2 * 0.6 * g)).epsilon(2e-3));
    // Without brakes, on a slope, wheels roll down: g (sin theta - mu_roll cos theta).
    json d = box("wheel", 0.6);
    slope(d);
    Simulation down = Simulation::from_config(d);
    down.advance_to(8.0);
    const double theta = std::atan(0.1);
    const Vec3 down_slope{-std::cos(theta), 0.0, std::sin(theta)};
    CHECK(dot(vec(down.get_values("motion.acceleration")), down_slope) ==
          doctest::Approx(g * (std::sin(theta) - 0.02 * std::cos(theta))).epsilon(1e-9));
}

TEST_CASE("ground contact: an undamped bounce keeps its energy, a damped one loses it as it should") {
    // A point mass of 10 kg with one contact at its centre, dropped from 1 m.
    auto ball = [](double damping) {
        json c = json::parse(R"json({
            "format_version": 1,
            "run": { "central_body": "flat_earth" },
            "setup": {
                "vehicle": { "mass": 10 },
                "initial_state": { "position": { "local": { "altitude": 1 } },
                                   "velocity": { "ned": [0, 0, 0] } },
                "models": { "gravity": { "type": "constant", "g": 9.81 },
                            "ground": { "type": "landing_gear", "kind": "skid",
                                        "position": [0, 0, 0], "stiffness": 1e5 } },
                "integrator": { "rtol": 1e-12, "atol": 1e-12 },
                "record": { "path": { "variables": ["time", "geo.altitude", "state.velocity"], "every": 0.0005 } }
            }
        })json");
        c["setup"]["models"]["ground"]["damping"] = damping;
        return c;
    };
    Simulation elastic = Simulation::from_config(ball(0.0));
    elastic.advance_to(0.9); // after the bounce, near the top
    const double v = elastic.get_values("state.velocity")[2];
    const double energy = 0.5 * v * v + g * elastic.get("geo.altitude");
    CHECK(energy == doctest::Approx(g * 1.0).epsilon(1e-9));
    // Damped: against an independent integration of m x'' = -m g + max(0, k d + c d'), from
    // the moment of touchdown (where the damper's force jumps) found exactly.
    const double c_damp = 300.0, k = 1e5, m = 10.0;
    double x = 0.0, xv = -std::sqrt(2 * g), t = std::sqrt(2 / g);
    auto accel = [&](double pos, double vel) {
        double f = 0.0;
        if (pos <= 0.0) { // in contact from the instant of touchdown
            f = std::max(0.0, k * -pos + c_damp * -vel);
        }
        return -g + f / m;
    };
    const double dt = 1e-7;
    while (t + dt <= 0.6) {
        const double a1 = accel(x, xv);
        const double a2 = accel(x + dt / 2 * xv, xv + dt / 2 * a1);
        const double a3 = accel(x + dt / 2 * (xv + dt / 2 * a1), xv + dt / 2 * a2);
        const double a4 = accel(x + dt * (xv + dt / 2 * a2), xv + dt * a3);
        x += dt * (xv + dt / 6 * (a1 + a2 + a3));
        xv += dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4);
        t += dt;
    }
    {
        const double rest = 0.6 - t; // the last part of a step, in free flight
        x += xv * rest - 0.5 * g * rest * rest;
        xv -= g * rest;
    }
    Simulation damped = Simulation::from_config(ball(c_damp));
    damped.advance_to(0.6);
    MESSAGE("damped bounce: altitude " << std::setprecision(12) << damped.get("geo.altitude")
                                       << " against " << x << ", climb "
                                       << damped.get_values("state.velocity")[2] << " against "
                                       << xv);
    CHECK(damped.get("geo.altitude") == doctest::Approx(x).epsilon(1e-9));
    CHECK(damped.get_values("state.velocity")[2] == doctest::Approx(-xv).epsilon(1e-9));
    CHECK(xv < 0.9 * std::sqrt(2 * g)); // energy was lost
}

TEST_CASE("ground contact: a steered nose wheel turns a tricycle on its circle") {
    // Nose wheel 2 m ahead, main wheels 0.5 m behind the centre of mass, 1 m to each side;
    // pushed slowly forwards against the rolling friction. With cornering stiffness in
    // proportion to the load the tricycle steers neutrally: the yaw rate is the speed at the
    // main gear over the wheelbase, times tan(steering).
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 1000, "inertia": [800, 1200, 1800] },
            "initial_state": { "position": { "local": { "altitude": 0.97 } },
                               "velocity": { "ned": [2, 0, 0] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "models": {
                "gravity": { "type": "constant", "g": 9.81 },
                "nose": { "type": "landing_gear", "position": [2, 0, 1], "stiffness": 5e4,
                          "damping": 5e3, "steering": 0.3 },
                "left": { "type": "landing_gear", "position": [-0.5, -1, 1], "stiffness": 1e5,
                          "damping": 1e4 },
                "right": { "type": "landing_gear", "position": [-0.5, 1, 1], "stiffness": 1e5,
                           "damping": 1e4 },
                "push": { "type": "force", "frame": "body", "components": ["0.02 * 9.81 * 1000", 0, 0] }
            },
            "integrator": { "rtol": 1e-10, "atol": 1e-10 }
        }
    })json");
    Simulation sim = Simulation::from_config(c);
    sim.advance_to(20.0);
    const double v_main = 0.5 * (sim.get("left.rolling_speed") + sim.get("right.rolling_speed"));
    const double r = sim.get_values("state.angular_velocity")[2];
    const double expected = v_main * std::tan(0.3) / 2.5;
    MESSAGE("tricycle: yaw rate " << r << " rad/s against " << expected << " on the kinematic circle");
    CHECK(r == doctest::Approx(expected).epsilon(1e-2));
}

TEST_CASE("ground contact over the rotating Earth: a box rests where it was put") {
    for (const char* frame : {"earth_fixed", "earth_inertial"}) {
        CAPTURE(frame);
        json c = box("skid", 0.5 - 1000 * 9.80 / 4e5);
        c["run"] = {{"central_body", "earth"}, {"integration_frame", frame}};
        c["setup"]["models"]["gravity"] = {{"type", "j2"}};
        c["setup"]["initial_state"]["position"] = {
            {"geodetic", {{"latitude", 0.9}, {"longitude", -1.2}, {"altitude", 0.5 - 1000 * 9.80 / 4e5}}}};
        c["setup"]["initial_state"]["angular_velocity"] = {{"earth", {0, 0, 0}}};
        Simulation sim = Simulation::from_config(c);
        sim.advance_to(5.0);
        const Vec3 settled = vec(sim.get_values("geo.position_fixed"));
        sim.advance_to(20.0);
        CHECK(norm(vec(sim.get_values("geo.position_fixed")) - settled) <= 1e-7);
        CHECK(sim.get("leg0.normal_force") == doctest::Approx(1000 * 9.81 / 4).epsilon(2e-3));
    }
}
