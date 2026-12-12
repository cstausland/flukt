// Checks the conventions written down in docs/conventions.md.

#include <flukt/flukt.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/math/vec3.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>

using namespace flukt;

namespace {

constexpr double pi = std::numbers::pi;
constexpr double tol = 1e-14;

void check_close(const Vec3& a, const Vec3& b, double eps = tol) {
    CHECK(std::abs(a.x - b.x) <= eps);
    CHECK(std::abs(a.y - b.y) <= eps);
    CHECK(std::abs(a.z - b.z) <= eps);
}

void check_close(const Mat3& a, const Mat3& b, double eps = tol) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            CHECK(std::abs(a(i, j) - b(i, j)) <= eps);
        }
    }
}

Vec3 launch_direction_ned(double azimuth, double elevation) {
    return {std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
            -std::sin(elevation)};
}

} // namespace

TEST_CASE("frame rotations map components into the rotated frame") {
    // Frame b is frame a rotated 90 degrees about z. The x axis of a points along -y of b.
    const Mat3 c_ba = frame_rotation_z(pi / 2);
    check_close(c_ba * Vec3{1, 0, 0}, {0, -1, 0});
    // Same idea about x and y.
    check_close(frame_rotation_x(pi / 2) * Vec3{0, 1, 0}, {0, 0, -1});
    check_close(frame_rotation_y(pi / 2) * Vec3{0, 0, 1}, {-1, 0, 0});
}

TEST_CASE("direction cosine matrices compose as c_ac = c_ab * c_bc") {
    const Mat3 c_ab = transpose(frame_rotation_z(0.3));
    const Mat3 c_bc = transpose(frame_rotation_x(-1.1));
    const Vec3 v_c{0.2, -0.7, 1.9};
    check_close((c_ab * c_bc) * v_c, c_ab * (c_bc * v_c));
}

TEST_CASE("quaternions are scalar first with the Hamilton product") {
    const Quat i{0, 1, 0, 0}, j{0, 0, 1, 0}, k{0, 0, 0, 1};
    const Quat ij = i * j;
    CHECK(ij.w == 0.0);
    CHECK(ij.x == 0.0);
    CHECK(ij.y == 0.0);
    CHECK(ij.z == 1.0);
    const Quat jk = j * k;
    CHECK(jk.x == 1.0);
    const Quat ki = k * i;
    CHECK(ki.y == 1.0);
}

TEST_CASE("an attitude quaternion matches its direction cosine matrix") {
    const Quat q_ab = normalized(Quat{0.9, -0.2, 0.3, 0.1});
    const Mat3 c_ab = to_matrix(q_ab);
    const Vec3 v_b{1.5, -2.0, 0.25};
    // v_a = q v conj(q)
    const Quat v{0, v_b.x, v_b.y, v_b.z};
    const Quat r = q_ab * v * conjugate(q_ab);
    check_close(r.vector_part(), c_ab * v_b, 1e-14);
    check_close(rotate(q_ab, v_b), c_ab * v_b, 1e-14);
    CHECK(std::abs(determinant(c_ab) - 1.0) < 1e-14);

    const Quat back = from_matrix(c_ab);
    CHECK(back.w >= 0.0);
    CHECK(std::abs(back.w - q_ab.w) < 1e-14);
    CHECK(std::abs(back.x - q_ab.x) < 1e-14);
    CHECK(std::abs(back.y - q_ab.y) < 1e-14);
    CHECK(std::abs(back.z - q_ab.z) < 1e-14);
}

TEST_CASE("from_matrix is accurate for rotations near 180 degrees") {
    for (const Vec3 axis :
         {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, 0, 1}, normalized(Vec3{1, 2, 3})}) {
        const Quat q = from_axis_angle(axis, pi - 1e-9);
        check_close(to_matrix(from_matrix(to_matrix(q))), to_matrix(q), 1e-13);
    }
}

TEST_CASE("quaternions compose as q_ac = q_ab * q_bc") {
    const Quat q_ab = normalized(Quat{0.5, 0.1, -0.4, 0.2});
    const Quat q_bc = normalized(Quat{-0.3, 0.8, 0.1, 0.4});
    check_close(to_matrix(q_ab * q_bc), to_matrix(q_ab) * to_matrix(q_bc), 1e-14);
}

TEST_CASE("quaternion kinematics: constant body rate about z turns the attitude about z") {
    // Integrate dq/dt = 0.5 q (0, w) with small Euler steps and compare with the exact rotation.
    const Vec3 omega_b{0, 0, 0.5};
    Quat q = Quat::identity();
    const double dt = 1e-5;
    for (int n = 0; n < 100000; ++n) {
        q = normalized(q + derivative(q, omega_b) * dt);
    }
    // After 1 s the body has yawed +0.5 rad: body x points 0.5 rad from north towards east.
    const Vec3 body_x_in_n = rotate(q, Vec3{1, 0, 0});
    check_close(body_x_in_n, {std::cos(0.5), std::sin(0.5), 0}, 1e-5);
}

TEST_CASE(
    "Euler angles: positive yaw turns the nose east, pitch raises it, roll lowers the right wing") {
    // c_nb columns are the body axes in north-east-down components.
    const Mat3 yawed = to_matrix(from_euler({pi / 2, 0, 0}));
    check_close(yawed.column(0), {0, 1, 0});

    const Mat3 pitched = to_matrix(from_euler({0, pi / 6, 0}));
    check_close(pitched.column(0), {std::cos(pi / 6), 0, -std::sin(pi / 6)});

    const Mat3 rolled = to_matrix(from_euler({0, 0, pi / 6}));
    check_close(rolled.column(1), {0, std::cos(pi / 6), std::sin(pi / 6)});
}

TEST_CASE("Euler angles: c_bn = R1(roll) R2(pitch) R3(yaw) and round trip") {
    const EulerAngles e{0.7, -0.4, 2.1};
    const Mat3 c_bn =
        frame_rotation_x(e.roll) * frame_rotation_y(e.pitch) * frame_rotation_z(e.yaw);
    check_close(transpose(c_bn), to_matrix(from_euler(e)), 1e-14);

    const EulerAngles back = to_euler(from_euler(e));
    CHECK(std::abs(back.yaw - e.yaw) < 1e-13);
    CHECK(std::abs(back.pitch - e.pitch) < 1e-13);
    CHECK(std::abs(back.roll - e.roll) < 1e-13);
}

TEST_CASE("launch direction: azimuth clockwise from north, elevation up") {
    check_close(launch_direction_ned(0, 0), {1, 0, 0});
    check_close(launch_direction_ned(pi / 2, 0), {0, 1, 0}, 1e-15);
    check_close(launch_direction_ned(0, pi / 2), {0, 0, -1}, 1e-15);
    // A launch direction equals the body x axis of yaw = azimuth, pitch = elevation.
    const Mat3 c_nb = to_matrix(from_euler({0.35, 1.2, 0}));
    check_close(c_nb.column(0), launch_direction_ned(0.35, 1.2), 1e-15);
}

TEST_CASE("skew matrix reproduces the cross product") {
    const Vec3 a{1, -2, 3}, b{0.5, 4, -1};
    check_close(skew(a) * b, cross(a, b));
}

TEST_CASE("the local orbit frame: z to the centre, y against the angular momentum") {
    json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
        "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 1, 1]},
                  "models": {"gravity": {"type": "point_mass"}},
                  "initial_state": {"position": {"cartesian": [7e6, 0, 0]},
                                    "velocity": {"cartesian": [0, 7500, 0]},
                                    "attitude": {"lvlh": {"yaw": 0, "pitch": 0, "roll": 0}}}}})json");
    // Aligned with the local orbit frame: body x along the motion (+y), body z towards the
    // centre (-x), body y against the angular momentum (-z).
    const Mat3 c_int_body =
        Mat3::load(Simulation::from_config(c).get_values("body.c_int_body").data());
    check_close(c_int_body.column(0), {0, 1, 0});
    check_close(c_int_body.column(1), {0, 0, -1});
    check_close(c_int_body.column(2), {-1, 0, 0});
    // Euler angles relative to it, in the 3-2-1 sequence, come back as given.
    c["setup"]["initial_state"]["attitude"]["lvlh"] = {
        {"yaw", 0.3}, {"pitch", -0.2}, {"roll", 1.1}};
    Simulation sim = Simulation::from_config(c);
    CHECK(sim.get("body.lvlh_yaw") == doctest::Approx(0.3).epsilon(1e-13));
    CHECK(sim.get("body.lvlh_pitch") == doctest::Approx(-0.2).epsilon(1e-13));
    CHECK(sim.get("body.lvlh_roll") == doctest::Approx(1.1).epsilon(1e-13));
}

TEST_CASE("rates relative to the local north-east-down frame follow the horizon") {
    // Flying north at 200 m/s, the local frame turns about its east axis at -v / (M + h)
    // relative to the Earth; flying east, about north at v / (N + h) and about down at
    // -v tan(lat) / (N + h).
    const double lat = 0.5, h = 3000.0, v = 200.0;
    const double a = 6378137.0, f = 1.0 / 298.257223563, e2 = f * (2.0 - f);
    const double w = std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));
    const double n = a / w + h, m = a * (1.0 - e2) / (w * w * w) + h;
    for (const bool north : {true, false}) {
        CAPTURE(north);
        json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
            "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 1, 1]},
                      "initial_state": {"attitude": {"euler": {"yaw": 0, "pitch": 0, "roll": 0}},
                                        "angular_velocity": {"ned": [0, 0, 0]}}}})json");
        c["setup"]["initial_state"]["position"]["geodetic"] = {
            {"latitude", lat}, {"longitude", 0.3}, {"altitude", h}};
        c["setup"]["initial_state"]["velocity"]["ned"] =
            north ? json::array({v, 0, 0}) : json::array({0, v, 0});
        Simulation sim = Simulation::from_config(c);
        // The body is aligned with north-east-down, so its rates relative to the Earth are the
        // local frame's.
        const std::vector<double> w_e = sim.get_values("body.angular_velocity_earth");
        const Vec3 expected = north ? Vec3{0, -v / m, 0} : Vec3{v / n, 0, -v * std::tan(lat) / n};
        check_close({w_e[0], w_e[1], w_e[2]}, expected, 1e-15);
    }
}

TEST_CASE("a quaternion can be relative to the inertial or the local orbit frame") {
    json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
        "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 1, 1]},
                  "models": {"gravity": {"type": "point_mass"}},
                  "initial_state": {"position": {"cartesian": [7e6, 0, 0]},
                                    "velocity": {"cartesian": [0, 7500, 0]}}}})json");
    const EulerAngles e{0.3, -0.2, 1.1};
    const Quat q = from_euler(e); // body to the reference frame, as for north-east-down
    for (const char* frame : {"inertial", "lvlh"}) {
        CAPTURE(frame);
        json by_angles = c;
        by_angles["setup"]["initial_state"]["attitude"][frame] = {
            {"yaw", e.yaw}, {"pitch", e.pitch}, {"roll", e.roll}};
        json by_quaternion = c;
        by_quaternion["setup"]["initial_state"]["attitude"] = {{"quaternion", {q.w, q.x, q.y, q.z}},
                                                               {"frame", frame}};
        check_close(
            Mat3::load(Simulation::from_config(by_angles).get_values("body.c_int_body").data()),
            Mat3::load(Simulation::from_config(by_quaternion).get_values("body.c_int_body").data()),
            1e-15);
    }
    // "ned" is the default.
    json ned = c;
    ned["setup"]["initial_state"]["attitude"] = {
        {"euler", {{"yaw", e.yaw}, {"pitch", e.pitch}, {"roll", e.roll}}}};
    json ned_q = c;
    ned_q["setup"]["initial_state"]["attitude"] = {{"quaternion", {q.w, q.x, q.y, q.z}},
                                                   {"frame", "ned"}};
    check_close(Mat3::load(Simulation::from_config(ned).get_values("body.c_int_body").data()),
                Mat3::load(Simulation::from_config(ned_q).get_values("body.c_int_body").data()),
                1e-15);
    json bad = c;
    bad["setup"]["initial_state"]["attitude"] = {{"quaternion", {1, 0, 0, 0}},
                                                 {"frame", "inertal"}};
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(bad),
                         doctest::Contains("Did you mean 'inertial'?"), ConfigError);
    bad["setup"]["initial_state"]["attitude"] = {{"euler", {{"yaw", 0}}}, {"frame", "inertial"}};
    CHECK_THROWS_AS((void)Simulation::from_config(bad), ConfigError);
}

TEST_CASE("Euler angles relative to north-east-down can be in the 1-2-3 sequence") {
    json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
        "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 1, 1]},
                  "initial_state": {"position": {"geodetic": {"latitude": 0.5, "longitude": 0.3, "altitude": 100}},
                                    "attitude": {"euler": {"yaw": 0.3, "pitch": -0.2, "roll": 1.1,
                                                           "sequence": "123"}}}}})json");
    // Roll about x, then pitch about the new y, then yaw about the new z: the same body as the
    // inertial form gives, with north-east-down in place of the inertial frame.
    const Mat3 c_ned_body =
        transpose(frame_rotation_z(0.3) * frame_rotation_y(-0.2) * frame_rotation_x(1.1));
    Simulation sim = Simulation::from_config(c);
    const Mat3 c_int_body = Mat3::load(sim.get_values("body.c_int_body").data());
    const Mat3 c_int_ned = Mat3::load(sim.get_values("frame.c_int_ned").data());
    check_close(transpose(c_int_ned) * c_int_body, c_ned_body, 1e-14);
    // The default sequence is 3-2-1, as without "sequence".
    c["setup"]["initial_state"]["attitude"]["euler"]["sequence"] = "321";
    sim = Simulation::from_config(c);
    CHECK(sim.get("body.yaw") == doctest::Approx(0.3).epsilon(1e-13));
    CHECK(sim.get("body.roll") == doctest::Approx(1.1).epsilon(1e-13));
}

TEST_CASE("rates relative to the local orbit frame hold the attitude in it") {
    // A circular orbit and point-mass gravity, with no torques: a body aligned with the local
    // orbit frame and at rest in it turns with the frame, at the mean motion about its y axis.
    json c = json::parse(R"json({"format_version": 1, "run": {"central_body": "earth"},
        "setup": {"motion": "6dof", "vehicle": {"mass": 1, "inertia": [1, 2, 3]},
                  "models": {"gravity": {"type": "point_mass"}},
                  "initial_state": {"position": {"cartesian": [7e6, 0, 0], "frame": "inertial"},
                                    "attitude": {"lvlh": {"yaw": 0, "pitch": 0, "roll": 0}},
                                    "angular_velocity": {"lvlh": [0, 0, 0]}},
                  "stop": "time >= 1500"}})json");
    const double mu = 3.986004418e14, r = 7e6;
    const double v = std::sqrt(mu / r);
    c["setup"]["initial_state"]["velocity"] = {{"cartesian", {0, v, 0}}, {"frame", "inertial"}};
    Simulation sim = Simulation::from_config(c);
    const std::vector<double> w = sim.get_values("state.angular_velocity");
    check_close({w[0], w[1], w[2]}, {0, -v / r, 0}, 1e-18);
    sim.run();
    // Within the integrator's accuracy: the orbit's position along the track is off by some
    // 0.25 m after 1500 s (3.6e-8 rad); a rate off by the orbit's would give 1.6 rad.
    CHECK(std::abs(sim.get("body.lvlh_pitch")) < 1e-7);
    CHECK(std::abs(sim.get("body.lvlh_yaw")) < 1e-9);
    CHECK(std::abs(sim.get("body.lvlh_roll")) < 1e-9);
}
