// Milestone 24: forces that depend on the accelerations (solved with the equations of motion),
// added mass, and the angular momentum of rotors.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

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

/// A body of 2 kg pushed along the north axis of a flat Earth, without gravity.
json pushed(const std::string& push) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 2 },
            "initial_state": { "position": { "local": { "altitude": 100 } },
                               "velocity": { "ned": [0, 0, 0] } },
            "models": { "push": { "type": "force", "frame": "ned" } },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
    c["setup"]["models"]["push"]["components"] = {push, 0, 0};
    return c;
}

/// A body in a fluid of constant density over a flat Earth, without gravity, with six degrees
/// of freedom.
json in_fluid() {
    return json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 10, "inertia": [1, 2, 2] },
            "initial_state": { "position": { "local": { "altitude": 100 } },
                               "velocity": { "ned": [0, 0, 0] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "models": {
                "atmosphere": { "type": "custom", "density": 1000, "pressure": 101325,
                                "temperature": 288.15 }
            },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
}

/// A free body in space (a flat Earth without gravity) with rotors, six degrees of freedom.
json spinning(const json& rotors, const std::vector<double>& inertia,
              const std::vector<double>& rates) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 5 },
            "initial_state": { "position": { "local": { "altitude": 100 } },
                               "velocity": { "ned": [0, 0, 0] },
                               "attitude": { "euler": { "yaw": 0.3, "pitch": 0.2, "roll": 0.1 } } },
            "integrator": { "rtol": 1e-13, "atol": 1e-13 }
        }
    })json");
    c["setup"]["vehicle"]["inertia"] = inertia;
    c["setup"]["vehicle"]["rotors"] = rotors;
    c["setup"]["initial_state"]["angular_velocity"]["inertial"] = rates;
    return c;
}

/// The total angular momentum in the (inertial) integration frame: C (I w + h).
Vec3 angular_momentum(const Simulation& sim) {
    const Mat3 c = mat(sim.get_values("body.c_int_body"));
    const Mat3 inertia = mat(sim.get_values("vehicle.inertia"));
    const Vec3 w = vec(sim.get_values("state.angular_velocity"));
    const Vec3 h = vec(sim.get_values("vehicle.rotor_angular_momentum"));
    return c * (inertia * w + h);
}

} // namespace

TEST_CASE("a force that depends on the acceleration is solved with the equations of motion") {
    // m a = 10 - 0.5 a: the 0.5 kg acts like added mass, a = 10 / 2.5.
    Simulation sim = Simulation::from_config(pushed("10 - 0.5 * motion.acceleration.x"));
    CHECK(sim.get("motion.acceleration.x") == doctest::Approx(4.0).epsilon(1e-14));
    sim.advance_to(3.0);
    CHECK(sim.get("motion.acceleration.x") == doctest::Approx(4.0).epsilon(1e-14));
    CHECK(sim.get_values("state.velocity")[0] == doctest::Approx(12.0).epsilon(1e-12));
    CHECK(sim.get("push.force.x") == doctest::Approx(8.0).epsilon(1e-14));
}

TEST_CASE("a force far from linear in the acceleration is solved by Newton's method") {
    // 2 a = 10 - 0.5 a^2, whose positive root is -2 + sqrt(24).
    Simulation sim = Simulation::from_config(
        pushed("10 - 0.5 * motion.acceleration.x * motion.acceleration.x"));
    CHECK(sim.get("motion.acceleration.x") == doctest::Approx(std::sqrt(24.0) - 2.0).epsilon(1e-11));
}

TEST_CASE("forces that cancel the mass have no acceleration that fits, and say so") {
    // 2 a = 2 a + 1: no solution.
    Simulation sim = Simulation::from_config(pushed("1 + 2 * motion.acceleration.x"));
    sim.advance_to(1.0);
    CHECK(sim.status().failed());
    CHECK(sim.status().message.find("singular") != std::string::npos);
}

TEST_CASE("forces can depend on the rates of the air data, solved exactly") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 1000, "inertia": [1000, 2000, 2500], "reference_area": 10,
                         "center_of_mass": [-0.3, 0.02, 0.1] },
            "initial_state": { "position": { "local": { "altitude": 1000 } },
                               "velocity": { "ned": [99, 3, 8] },
                               "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } },
                               "angular_velocity": { "inertial": [0.1, -0.2, 0.05] } },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 },
            "models": {
                "gravity": { "type": "constant" },
                "atmosphere": { "type": "us1976" },
                "aerodynamics": { "type": "coefficients", "reference_span": 8,
                                  "reference_chord": 1.5, "reference_point": [0.2, 0, -0.1],
                                  "force_axes": "stability",
                                  "force_coefficients": ["0.03 + 0.5 * aero.airspeed_rate * 1.5 / (2 * aero.airspeed^2)",
                                                         "-0.6 * aero.beta - 0.3 * aero.beta_rate * 8 / (2 * aero.airspeed)",
                                                         "5 * aero.alpha + 2 * aero.alpha_rate * 1.5 / (2 * aero.airspeed)"],
                                  "moment_coefficients": ["-0.1 * aero.beta",
                                                          "-0.5 * aero.alpha - 6 * aero.alpha_rate * 1.5 / (2 * aero.airspeed)",
                                                          "0.1 * aero.beta + 0.2 * aero.beta_rate * 8 / (2 * aero.airspeed)"] }
            }
        }
    })json");
    Simulation sim = Simulation::from_config(c);
    sim.advance_to(1.5);
    // The forces are those of the rates the accelerations give.
    const double qs = sim.get("aero.dynamic_pressure") * 10.0;
    const double a = sim.get("aero.alpha");
    const double speed = sim.get("aero.airspeed");
    const double lift = 5 * a + 2 * sim.get("aero.alpha_rate") * 1.5 / (2 * speed);
    const double drag = 0.03 + 0.5 * sim.get("aero.airspeed_rate") * 1.5 / (2 * speed * speed);
    const Vec3 f = vec(sim.get_values("aerodynamics.force_body"));
    CHECK(f.x == doctest::Approx((-drag * std::cos(a) + lift * std::sin(a)) * qs).epsilon(1e-12));
    CHECK(f.z == doctest::Approx((-drag * std::sin(a) - lift * std::cos(a)) * qs).epsilon(1e-12));
    CHECK(std::abs(sim.get("aero.alpha_rate")) > 0.01); // the check is not trivial
    // And the rates are those of the motion.
    const double h = 2e-4;
    Simulation before = Simulation::from_config(c);
    before.advance_to(1.5 - h);
    Simulation after = Simulation::from_config(c);
    after.advance_to(1.5 + h);
    for (const char* name : {"aero.alpha", "aero.beta", "aero.airspeed"}) {
        CAPTURE(name);
        const std::string rate = std::string(name) + "_rate";
        const double diff = (after.get(name) - before.get(name)) / (2 * h);
        CHECK(sim.get(rate) == doctest::Approx(diff).epsilon(1e-6));
    }
    // aero.velocity_body_rate and aero.angular_acceleration likewise.
    for (const char* name : {"aero.velocity_body", "aero.angular_velocity"}) {
        CAPTURE(name);
        const std::string rate = std::string(name) == "aero.velocity_body"
                                     ? "aero.velocity_body_rate"
                                     : "aero.angular_acceleration";
        const Vec3 diff = (vec(after.get_values(name)) - vec(before.get_values(name))) / (2 * h);
        const Vec3 r = vec(sim.get_values(rate));
        CHECK(norm(r - diff) <= 1e-6 * norm(r));
    }
}

TEST_CASE("the angular acceleration relative to the air includes the Earth's rotation") {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_inertial" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 1000, "inertia": [1000, 2000, 2500] },
            "initial_state": { "position": { "geodetic": { "latitude": 0.7, "longitude": 0.2,
                                                           "altitude": 1000 } },
                               "velocity": { "ned": [99, 3, 8] },
                               "attitude": { "euler": { "yaw": 0.4, "pitch": 0.1, "roll": 0.2 } },
                               "angular_velocity": { "inertial": [0.3, -0.2, 0.25] } },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 },
            "models": {
                "gravity": { "type": "j2" },
                "atmosphere": { "type": "us1976" },
                "spin": { "type": "moment", "frame": "body", "components": [30, -50, 20] }
            }
        }
    })json");
    for (const char* frame : {"earth_inertial", "earth_fixed"}) {
        CAPTURE(frame);
        c["run"]["integration_frame"] = frame;
        Simulation sim = Simulation::from_config(c);
        sim.advance_to(1.0);
        const double h = 1e-3;
        Simulation before = Simulation::from_config(c);
        before.advance_to(1.0 - h);
        Simulation after = Simulation::from_config(c);
        after.advance_to(1.0 + h);
        const Vec3 diff = (vec(after.get_values("aero.angular_velocity")) -
                           vec(before.get_values("aero.angular_velocity"))) /
                          (2 * h);
        const Vec3 r = vec(sim.get_values("aero.angular_acceleration"));
        const Vec3 inertial = vec(sim.get_values("motion.angular_acceleration"));
        CHECK(norm(r - diff) <= 1e-8);
        CHECK(norm(r - inertial) > 1e-6); // the Earth's rotation shows
    }
}

TEST_CASE("added mass: a sphere pushed through a fluid accelerates as if heavier") {
    json c = in_fluid();
    c["setup"]["models"]["added"] = {{"type", "added_mass"}, {"mass", {5, 5, 5}}};
    c["setup"]["models"]["push"] = {{"type", "force"}, {"frame", "body"}, {"components", {30, -15, 6}}};
    Simulation sim = Simulation::from_config(c);
    const Vec3 a = vec(sim.get_values("motion.acceleration"));
    CHECK(a.x == doctest::Approx(2.0).epsilon(1e-13));
    CHECK(a.y == doctest::Approx(-1.0).epsilon(1e-13));
    CHECK(a.z == doctest::Approx(0.4).epsilon(1e-13));
    sim.advance_to(2.0);
    CHECK(vec(sim.get_values("state.velocity")).x == doctest::Approx(4.0).epsilon(1e-11));
    CHECK(vec(sim.get_values("added.force_body")).x == doctest::Approx(-10.0).epsilon(1e-12));
}

TEST_CASE("added mass: a body moving at an angle feels Munk's moment") {
    json c = in_fluid();
    c["setup"]["models"]["added"] = {{"type", "added_mass"}, {"mass", {2, 20, 20}}};
    const double u = 3.0, w = 1.5;
    c["setup"]["initial_state"]["velocity"]["ned"] = {u, 0, w};
    Simulation sim = Simulation::from_config(c);
    // M = -u x P = (A_z - A_x) u w about y, turning the body broadside to the flow.
    const Vec3 m = vec(sim.get_values("added.moment"));
    CHECK(m.y == doctest::Approx((20.0 - 2.0) * u * w).epsilon(1e-13));
    CHECK(std::abs(m.x) + std::abs(m.z) <= 1e-12);
    // Without rotation the body keeps its velocity: the force is zero.
    CHECK(norm(vec(sim.get_values("motion.acceleration"))) <= 1e-13);
}

TEST_CASE("added mass about an offset point, with rotation and coupling, conserves energy") {
    // A rigid body in an ideal fluid at rest: the kinetic energy of body and fluid together,
    // 1/2 m v.v + 1/2 w.I w + 1/2 nu.A nu, does not change.
    json c = in_fluid();
    c["setup"]["vehicle"]["inertia"] = {4, 9, 7};
    c["setup"]["vehicle"]["center_of_mass"] = {0.1, -0.05, 0.2};
    c["setup"]["models"]["added"] = {
        {"type", "added_mass"},
        {"mass", {3, 6, 8}},
        {"inertia", {1, 2, 2.5}},
        {"coupling", {0.1, 0, 0.3, 0, -0.2, 0, 0.4, 0, 0.1}},
        {"reference_point", {0.5, 0.0, -0.1}}};
    c["setup"]["initial_state"]["velocity"]["ned"] = {2.0, 0.5, 1.0};
    c["setup"]["initial_state"]["angular_velocity"]["inertial"] = {0.4, -0.3, 0.6};
    auto energy = [](const Simulation& s) {
        const Vec3 v = vec(s.get_values("aero.velocity_body"));
        const Vec3 w = vec(s.get_values("aero.angular_velocity"));
        const Vec3 offset = Vec3{0.5, 0.0, -0.1} - Vec3{0.1, -0.05, 0.2};
        const Vec3 u = v + cross(w, offset);
        const Mat3 a11 = Mat3::from_rows({3, 0, 0}, {0, 6, 0}, {0, 0, 8});
        const Mat3 a22 = Mat3::from_rows({1, 0, 0}, {0, 2, 0}, {0, 0, 2.5});
        const Mat3 a12 = Mat3::from_rows({0.1, 0, 0.3}, {0, -0.2, 0}, {0.4, 0, 0.1});
        const Mat3 inertia = Mat3::from_rows({4, 0, 0}, {0, 9, 0}, {0, 0, 7});
        return 0.5 * 10.0 * dot(v, v) + 0.5 * dot(w, inertia * w) + 0.5 * dot(u, a11 * u) +
               dot(u, a12 * w) + 0.5 * dot(w, a22 * w);
    };
    Simulation sim = Simulation::from_config(c);
    const double e0 = energy(sim);
    sim.advance_to(20.0);
    MESSAGE("added mass: relative change of the kinetic energy in 20 s: "
            << (energy(sim) - e0) / e0);
    CHECK(energy(sim) == doctest::Approx(e0).epsilon(1e-9));
    CHECK(norm(vec(sim.get_values("aero.angular_velocity")) - Vec3{0.4, -0.3, 0.6}) > 0.05);
}

TEST_CASE("rotors: a gyrostat nutates at the rate the rotor's spin sets") {
    // Symmetric about x (inertia 1 axial, 2 transverse) with a rotor of 0.1 kg m^2 spinning at
    // 100 rad/s about x: the transverse rotation turns at ((1 - 2) w_x + h) / 2 = 4 rad/s.
    const json rotors = {{"wheel", {{"axis", {1, 0, 0}}, {"inertia", 0.1}, {"speed", 100}}}};
    Simulation sim = Simulation::from_config(spinning(rotors, {1, 2, 2}, {2.0, 0.1, 0.0}));
    const double t = 1.3;
    sim.advance_to(t);
    const Vec3 w = vec(sim.get_values("state.angular_velocity"));
    MESSAGE("gyrostat: transverse rotation off the exact solution by "
            << norm(Vec3{0, w.y, w.z} - Vec3{0, 0.1 * std::cos(4.0 * t), 0.1 * std::sin(4.0 * t)})
            << " rad/s");
    CHECK(w.x == doctest::Approx(2.0).epsilon(1e-12));
    CHECK(w.y == doctest::Approx(0.1 * std::cos(4.0 * t)).epsilon(1e-10));
    CHECK(w.z == doctest::Approx(0.1 * std::sin(4.0 * t)).epsilon(1e-10));
}

TEST_CASE("rotors: spinning up, tilting and coasting rotors keep the total angular momentum") {
    // Without external moments the angular momentum of body and rotors is constant in inertial
    // space, whatever the rotors do inside: a rotor spun up by a motor, one whose speed is
    // integrated, and one whose axis turns.
    const json rotors = {
        {"motor", {{"axis", {0.6, 0, 0.8}}, {"inertia", 0.05}, {"speed", "40 * time"}}},
        {"coasting", {{"axis", {0, 1, 0}}, {"inertia", 0.02}, {"speed", {{"initial", 10}, {"rate", "5 - 0.1 * vehicle.coasting.speed"}}}}},
        {"tilting", {{"axis", {"cos(0.5 * time)", "sin(0.5 * time)", 0}}, {"inertia", 0.03}, {"speed", 80}}}};
    Simulation sim = Simulation::from_config(spinning(rotors, {1, 2, 3}, {0.2, -0.1, 0.3}));
    const Vec3 h0 = angular_momentum(sim);
    sim.advance_to(10.0);
    const Vec3 h1 = angular_momentum(sim);
    MESSAGE("rotors: relative change of the angular momentum in 10 s: " << norm(h1 - h0) / norm(h0));
    CHECK(norm(h1 - h0) <= 1e-10 * norm(h0));
    // The rotors did change the body's rotation.
    CHECK(norm(vec(sim.get_values("state.angular_velocity")) - Vec3{0.2, -0.1, 0.3}) > 0.5);
    CHECK(sim.get("vehicle.motor.speed_rate") == doctest::Approx(40.0));
}

TEST_CASE("rotors need rates of change that Flukt can find") {
    json c = spinning({{"fan", {{"axis", {1, 0, 0}}, {"inertia", 0.1}, {"speed", "aero.airspeed"}}}},
                      {1, 2, 3}, {0, 0, 0});
    c["setup"]["models"]["atmosphere"] = {{"type", "us1976"}};
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("vehicle.rotors.fan"));
    json d = spinning({{"fan", {{"axis", {1, 0, 0}}, {"inertia", 0.1}}}}, {1, 2, 3}, {0, 0, 0});
    CHECK_THROWS_WITH((void)Simulation::from_config(d), doctest::Contains("needs its \"speed\""));
}
