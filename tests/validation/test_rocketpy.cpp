// A rocket flight against RocketPy 1.14.0 (tests/data/rocketpy). Flukt is set up with the
// physics RocketPy uses (rocketpy_rocket.jsonc); variants then show what Flukt's own choices
// change: its US Standard Atmosphere 1976 instead of RocketPy's approximation of it, and its own
// terms for the changing mass (jet damping and others) instead of RocketPy's.

#include <flukt/flukt.hpp>
#include <flukt/io/json.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

namespace {

const std::string folder = std::string(FLUKT_TEST_DATA_DIR) + "/rocketpy";
constexpr double deg = std::numbers::pi / 180.0;

/// One row of RocketPy's flight: time, x, y, z (east, north, up), vx, vy, vz, the quaternion
/// e0..e3 (body to east-north-up, third body axis towards the nose) and the angular velocity
/// w1..w3 in its body frame.
using Row = std::array<double, 14>;

std::vector<Row> reference() {
    std::ifstream in(folder + "/rocketpy_flight.csv");
    REQUIRE(in.good());
    std::vector<Row> rows;
    std::string line;
    bool header = true;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (header) {
            header = false;
            continue;
        }
        std::stringstream s(line);
        Row row{};
        std::string cell;
        for (double& x : row) {
            REQUIRE(std::getline(s, cell, ','));
            x = std::stod(cell);
        }
        rows.push_back(row);
    }
    REQUIRE(rows.size() > 300);
    return rows;
}

json configuration() {
    std::ifstream in(folder + "/rocketpy_rocket.jsonc");
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return parse_json(s.str(), "rocketpy_rocket.jsonc");
}

/// RocketPy's body-to-east-north-up matrix from its quaternion.
Mat3 rocketpy_matrix(double e0, double e1, double e2, double e3) {
    Mat3 k;
    k(0, 0) = 1 - 2 * (e2 * e2 + e3 * e3);
    k(0, 1) = 2 * (e1 * e2 - e0 * e3);
    k(0, 2) = 2 * (e1 * e3 + e0 * e2);
    k(1, 0) = 2 * (e1 * e2 + e0 * e3);
    k(1, 1) = 1 - 2 * (e1 * e1 + e3 * e3);
    k(1, 2) = 2 * (e2 * e3 - e0 * e1);
    k(2, 0) = 2 * (e1 * e3 - e0 * e2);
    k(2, 1) = 2 * (e2 * e3 + e0 * e1);
    k(2, 2) = 1 - 2 * (e1 * e1 + e2 * e2);
    return k;
}

/// North-east-down components to east-north-up (the map is its own inverse).
Vec3 enu(const Vec3& ned) {
    return {ned.y, ned.x, -ned.z};
}

Vec3 values(const Simulation& sim, std::string_view name) {
    const std::vector<double> v = sim.get_values(name);
    return {v[0], v[1], v[2]};
}

struct Differences {
    double position = 0;      ///< m
    double velocity = 0;      ///< m/s
    double axis = 0;          ///< rad, between the rockets' axes
    double rotation = 0;      ///< rad/s, angular velocity in the ground frame
    double apogee_height = 0; ///< m
    double apogee_time = 0;   ///< s
    double apogee_point = 0;  ///< m, distance between the apogees
    std::size_t rows = 0;     ///< rows of RocketPy's flight compared (before both apogees)
    std::size_t reference_rows = 0;
};

Differences compare(const json& config) {
    const std::vector<Row> ref = reference();
    Simulation sim = Simulation::from_config(config, folder);
    Differences d;
    d.reference_rows = ref.size();
    // The last row is RocketPy's apogee, compared below.
    for (std::size_t i = 1; i + 1 < ref.size(); ++i) {
        const Row& row = ref[i];
        if (!sim.advance_to(row[0]).running()) {
            break; // Flukt reached its apogee first
        }
        ++d.rows;
        const Vec3 position = enu(values(sim, "state.position"));
        const Vec3 velocity = enu(values(sim, "state.velocity"));
        const std::vector<double> c = sim.get_values("body.c_int_body");
        const Vec3 axis = enu(Vec3{c[0], c[3], c[6]});
        const Vec3 w = values(sim, "state.angular_velocity");
        const Vec3 rotation =
            enu(Vec3{c[0] * w.x + c[1] * w.y + c[2] * w.z, c[3] * w.x + c[4] * w.y + c[5] * w.z,
                     c[6] * w.x + c[7] * w.y + c[8] * w.z});

        const Mat3 k = rocketpy_matrix(row[7], row[8], row[9], row[10]);
        const Vec3 ref_axis{k(0, 2), k(1, 2), k(2, 2)};
        const Vec3 ref_rotation = k * Vec3{row[11], row[12], row[13]};
        d.position = std::max(d.position, norm(position - Vec3{row[1], row[2], row[3]}));
        d.velocity = std::max(d.velocity, norm(velocity - Vec3{row[4], row[5], row[6]}));
        d.axis = std::max(d.axis, std::atan2(norm(cross(axis, ref_axis)), dot(axis, ref_axis)));
        d.rotation = std::max(d.rotation, norm(rotation - ref_rotation));
    }
    // Flukt's flight phase ends at the apogee, found as the moment the vertical velocity
    // turns; RocketPy's last row is its apogee.
    REQUIRE(sim.run().finished());
    const Row& apogee = ref.back();
    const Vec3 position = enu(values(sim, "state.position"));
    d.apogee_time = sim.time() - apogee[0];
    d.apogee_height = position.z - apogee[3];
    d.apogee_point = norm(position - Vec3{apogee[1], apogee[2], apogee[3]});
    MESSAGE("largest differences from RocketPy: position "
            << d.position << " m, velocity " << d.velocity << " m/s, axis " << d.axis / deg
            << " deg, angular velocity " << d.rotation << " rad/s; apogee " << d.apogee_height
            << " m higher, " << d.apogee_time << " s later, " << d.apogee_point << " m away");
    return d;
}

} // namespace

TEST_CASE("RocketPy comparison: Flukt with RocketPy's physics flies as RocketPy does") {
    const Differences d = compare(configuration());
    CHECK(d.rows == d.reference_rows - 2);
    // What remains is mostly RocketPy's propellant mass, a spline that overshoots the ignition
    // ramp by 0.7 g for 0.05 s, which costs 1.2e-5 m/s (0.13 mm at apogee).
    CHECK(d.position < 1e-3);
    CHECK(d.velocity < 1e-4);
    CHECK(d.axis < 1e-3 * deg);
    CHECK(d.rotation < 1e-5);
    CHECK(std::abs(d.apogee_height) < 1e-3);
    CHECK(std::abs(d.apogee_time) < 1e-4);
}

TEST_CASE("RocketPy comparison: Flukt's US Standard Atmosphere 1976 instead of RocketPy's") {
    // RocketPy's speed of sound is linear in height through the troposphere (0.13 % low at
    // 2 km), and its density 0.007 % off; here that moves the apogee by 2.5 mm.
    json config = configuration();
    config["setup"]["models"]["atmosphere"] = {{"type", "us1976"}};
    config["setup"]["variables"]["speed_of_sound"] = "atmosphere.speed_of_sound";
    const Differences d = compare(config);
    CHECK(d.apogee_point > 0.001);
    CHECK(d.apogee_point < 0.01);
}

namespace {

/// The configuration with Flukt's own terms for the changing mass instead of RocketPy's: the
/// thrust acts at the nozzle, 1.2 m behind the centre of mass.
json with_own_terms() {
    json config = configuration();
    config["phases"][1].erase("models");
    config["setup"]["models"]["thrust"]["position"] = {"-rp.nozzle_to_cdm", 0, 0};
    return config;
}

/// The position at the end of a run.
Vec3 end_position(const json& config) {
    Simulation sim = Simulation::from_config(config, folder);
    REQUIRE(sim.run().finished());
    return values(sim, "state.position");
}

} // namespace

TEST_CASE("RocketPy comparison: Flukt's own terms for the changing mass instead of RocketPy's") {
    // They differ from RocketPy's in two ways (see the next test); here that moves the apogee
    // by 0.56 m, nearly all of it RocketPy's force for the changing flow inside the motor.
    const Differences d = compare(with_own_terms());
    CHECK(d.apogee_point > 0.3);
    CHECK(d.apogee_point < 1.0);
}

TEST_CASE("RocketPy comparison: Flukt's terms are RocketPy's with two changes") {
    // RocketPy's terms, written as expressions in rocketpy_rocket.jsonc, changed in two ways:
    // the nozzle as a point on the axis (RocketPy's nozzle tensor takes in the exit's area too),
    // and no force for the changing flow inside the motor (a thrust measured on a stand contains
    // it). The result must be Flukt's own model. (RocketPy 1.13.0 differed in two more ways,
    // which 1.14.0 corrects: a quarter of the squared distance to the nozzle in the jet damping,
    // and the vector to the nozzle pointing the other way in the Coriolis force.)
    json changed = configuration();
    json& m = changed["setup"]["models"];
    m["mass_flow_force"]["components"] = {0, "-2 * mass_rate * r * rp.nozzle_to_cdm",
                                          "2 * mass_rate * q * rp.nozzle_to_cdm"};
    const std::string transverse =
        "mass_rate * (rp.nozzle_to_cdm^2 - rp.propellant_inertia_transverse_per_kg)";
    m["mass_flow_moment"]["components"] = {
        "-mass_rate * rp.propellant_inertia_axial_per_kg * p", transverse + " * q",
        transverse + " * r"};
    const double distance = norm(end_position(changed) - end_position(with_own_terms()));
    MESSAGE("Flukt's terms against RocketPy's with the two changes: " << distance << " m");
    CHECK(distance < 1e-8);
}

TEST_CASE("RocketPy comparison: without any terms for the changing mass") {
    // Without the nozzle's position, Flukt adds no terms for the changing mass: the apogee
    // moves by 4.5 m.
    json config = configuration();
    config["phases"][1].erase("models");
    const Differences d = compare(config);
    CHECK(d.apogee_point > 3.0);
    CHECK(d.apogee_point < 6.0);
}
