// Milestone 10 acceptance: NASA's orbital six-degree-of-freedom check cases (NASA/TM-2015-
// 218675, Volume II, section C.2). Flukt must stay within the range of the participating tools'
// results, widened by a margin per quantity: a fixed minimum, or 5 % of the tools' own range if
// that is larger. The reference data is in tests/data/nesc_orbital; see its README.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

// The cases need the Earth's full orientation and the Sun and Moon, so ERFA.
#if FLUKT_WITH_ERFA

namespace {

constexpr double deg = std::numbers::pi / 180.0;

struct Envelope {
    std::vector<std::string> names;
    std::vector<std::vector<double>> rows; // time, then (min, max) per name
    double at(std::size_t row, const std::string& name, bool max) const {
        for (std::size_t i = 0; i < names.size(); ++i) {
            if (names[i] == name) {
                return rows[row][1 + 2 * i + (max ? 1 : 0)];
            }
        }
        FAIL("no column " << name);
        return 0.0;
    }
};

Envelope read_envelope(const std::string& path) {
    std::ifstream in(path);
    REQUIRE(in);
    Envelope e;
    std::string line;
    bool header = false;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::stringstream ss(line);
        std::string cell;
        std::vector<std::string> cells;
        while (std::getline(ss, cell, ',')) {
            cells.push_back(cell);
        }
        if (!header) {
            for (std::size_t i = 1; i < cells.size(); i += 2) {
                e.names.push_back(cells[i].substr(0, cells[i].size() - 4)); // drop "_min"
            }
            header = true;
            continue;
        }
        std::vector<double> row;
        for (const std::string& c : cells) {
            row.push_back(c.empty() ? std::nan("") : std::stod(c));
        }
        e.rows.push_back(row);
    }
    return e;
}

struct Case {
    std::string id;
    std::string vehicle; // iss, sphere, cylinder
    bool elliptical = false;
    int harmonics = 0; // degree and order, 0 for a point mass
    bool third_bodies = false;
    bool gravity_gradient = false;
    double force[3] = {0, 0, 0}; // body frame, N
    double moment[3] = {0, 0, 0};
    double burn_start = 0.0, burn_end = 0.0;
};

json configuration(const Case& c, const Envelope& env) {
    json cfg = json::parse(R"json({
        "format_version": 1,
        "run": {
            "central_body": { "name": "earth", "mu": 3.98600436e14, "equatorial_radius": 6378137.0,
                              "flattening": 0.0033523298692591 },
            "epoch": "2007-11-20T00:00:00Z",
            "earth_orientation": { "mode": "full", "data": { "ut1_minus_utc": -0.469 } }
        },
        "setup": {
            "motion": "6dof",
            "integrator": { "method": "dop853", "rtol": 1e-13, "atol": 1e-9,
                            "tolerances": { "state.position": { "rtol": 0, "atol": 1e-5 } } }
        }
    })json");
    json& s = cfg["setup"];
    // Orbits: NASA/TM-2015-218675 Vol. II, Tables 45 and 46 (J2000).
    if (c.elliptical) {
        s["initial_state"]["position"] = {{"cartesian", {-4315967.74, 960356.20, 5167269.53}},
                                          {"frame", "j2000"}};
        s["initial_state"]["velocity"] = {{"cartesian", {129.091037, -7491.513855, 1452.515654}},
                                          {"frame", "j2000"}};
    } else {
        s["initial_state"]["position"] = {{"cartesian", {-4292653.41, 955168.47, 5139356.57}},
                                          {"frame", "j2000"}};
        s["initial_state"]["velocity"] = {{"cartesian", {109.649663, -7527.726490, 1484.521489}},
                                          {"frame", "j2000"}};
    }
    // Vehicles: Tables 3, 6 and 19. The products of inertia enter with a minus sign (eq. 3).
    if (c.vehicle == "iss") {
        s["vehicle"] = {
            {"mass", 400000.0},
            {"inertia",
             {1.02e8, -6.96e6, -5.48e6, -6.96e6, 0.91e8, 5.9e5, -5.48e6, 5.9e5, 1.64e8}}};
    } else if (c.vehicle == "sphere") {
        const double i = 2.0 / (5.0 * std::numbers::pi);
        s["vehicle"] = {{"mass", 1.0}, {"inertia", {i, i, i}}};
    } else {
        s["vehicle"] = {{"mass", 1000.0}, {"inertia", {500.0, 12250.0, 12250.0}}};
    }
    // Attitude relative to the local orbit frame, and the body rates the tools started from.
    if (c.vehicle == "cylinder" && c.gravity_gradient) {
        s["initial_state"]["attitude"]["lvlh"] = {
            {"roll", 0.0}, {"pitch", 85.0 * deg}, {"yaw", 1.0 * deg}, {"sequence", "123"}};
    } else if (c.vehicle == "cylinder") {
        s["initial_state"]["attitude"]["lvlh"] = {{"roll", 0.0}, {"pitch", 0.0}, {"yaw", 0.0}};
    } else {
        s["initial_state"]["attitude"]["lvlh"] = {
            {"roll", 0.0}, {"pitch", -11.6 * deg}, {"yaw", 0.0}};
    }
    s["initial_state"]["angular_velocity"]["inertial"] = {
        env.at(0, "bodyAngularRateWrtEi_rad_s_Roll", false),
        env.at(0, "bodyAngularRateWrtEi_rad_s_Pitch", false),
        env.at(0, "bodyAngularRateWrtEi_rad_s_Yaw", false)};
    // Gravity: inverse square, or GEM-T1 harmonics (Table 74), and the Sun and Moon (Table 73).
    if (c.harmonics > 0) {
        s["models"]["gravity"] = {
            {"type", "harmonics"},
            {"coefficients", std::string(FLUKT_TEST_DATA_DIR) + "/nesc_orbital/gem_t1_8x8.gfc"},
            {"degree", c.harmonics}};
    } else {
        s["models"]["gravity"] = {{"type", "point_mass"}, {"mu", 3.98600436e14}};
    }
    if (c.third_bodies) {
        s["models"]["sun"] = {{"type", "third_body"}, {"body", "sun"}, {"mu", 1.3271244e20}};
        s["models"]["moon"] = {{"type", "third_body"}, {"body", "moon"}, {"mu", 4.90266e12}};
    }
    if (c.gravity_gradient) {
        s["models"]["gradient"] = {{"type", "gravity_gradient"}, {"mu", 3.98600436e14}};
    }
    // A force or torque applied between two times, through the centre of mass.
    if (c.burn_end > 0.0) {
        s["models"]["push"] = {{"type", "force"},
                               {"frame", "body"},
                               {"components", {c.force[0], c.force[1], c.force[2]}},
                               {"active", false}};
        s["models"]["twist"] = {{"type", "moment"},
                                {"frame", "body"},
                                {"components", {c.moment[0], c.moment[1], c.moment[2]}},
                                {"active", false}};
        cfg["phases"] = json::array(
            {{{"name", "before"}, {"until", "time >= " + std::to_string(c.burn_start)}},
             {{"name", "applied"},
              {"models", {{"push", {{"active", true}}}, {"twist", {{"active", true}}}}},
              {"until", "time >= " + std::to_string(c.burn_end)}},
             {{"name", "after"},
              {"models", {{"push", {{"active", false}}}, {"twist", {{"active", false}}}}}}});
    }
    return cfg;
}

/// Margins: the smallest widening of the tools' range per kind of quantity. Earth-fixed positions
/// get an angle: the tools used an older Earth orientation model, which puts them a nearly
/// constant 10 milliarcseconds (0.33 m in low orbit) away from Flukt's IAU 2006/2000A.
double fixed_margin(const std::string& name, double radius) {
    if (name.starts_with("eiPosition")) {
        return 0.1; // m
    }
    if (name.starts_with("eiVelocity")) {
        return 1e-4; // m/s
    }
    if (name.starts_with("gePosition")) {
        return 1e-7 * radius; // 20 milliarcseconds
    }
    if (name.starts_with("bodyAngularRate")) {
        return 1e-10; // rad/s
    }
    return 1e-6; // rad: Euler angles
}

void run_case(const Case& c) {
    CAPTURE(c.id);
    const Envelope env =
        read_envelope(std::string(FLUKT_TEST_DATA_DIR) + "/nesc_orbital/orbit_" + c.id + ".csv");
    Simulation sim = Simulation::from_config(configuration(c, env));
    const Mat3 j2000_from_icrf = transpose(icrf_from_j2000());
    std::map<std::string, double> worst; // largest excess over the range, per quantity
    for (std::size_t row = 0; row < env.rows.size(); ++row) {
        const double t = env.rows[row][0];
        sim.advance_to(t);
        REQUIRE(sim.status().running());
        const Vec3 r =
            j2000_from_icrf * Vec3{sim.get("inertial.position.x"), sim.get("inertial.position.y"),
                                   sim.get("inertial.position.z")};
        const Vec3 v =
            j2000_from_icrf * Vec3{sim.get("inertial.velocity.x"), sim.get("inertial.velocity.y"),
                                   sim.get("inertial.velocity.z")};
        const std::map<std::string, double> ours{
            {"eiPosition_m_X", r.x},
            {"eiPosition_m_Y", r.y},
            {"eiPosition_m_Z", r.z},
            {"eiVelocity_m_s_X", v.x},
            {"eiVelocity_m_s_Y", v.y},
            {"eiVelocity_m_s_Z", v.z},
            {"gePosition_m_X", sim.get("geo.position_fixed.x")},
            {"gePosition_m_Y", sim.get("geo.position_fixed.y")},
            {"gePosition_m_Z", sim.get("geo.position_fixed.z")},
            {"bodyAngularRateWrtEi_rad_s_Roll", sim.get("state.angular_velocity.x")},
            {"bodyAngularRateWrtEi_rad_s_Pitch", sim.get("state.angular_velocity.y")},
            {"bodyAngularRateWrtEi_rad_s_Yaw", sim.get("state.angular_velocity.z")},
            {"eulerAngle_rad_Roll", sim.get("body.lvlh_roll")},
            {"eulerAngle_rad_Pitch", sim.get("body.lvlh_pitch")},
            {"eulerAngle_rad_Yaw", sim.get("body.lvlh_yaw")}};
        for (const auto& entry : ours) {
            const auto& name = entry.first;
            const auto& value0 = entry.second;
            const double lo = env.at(row, name, false);
            const double hi = env.at(row, name, true);
            if (std::isnan(lo)) {
                continue;
            }
            double value = value0;
            if (name.starts_with("eulerAngle")) {
                // The same branch as the tools'.
                const double mid = 0.5 * (lo + hi);
                value -=
                    2.0 * std::numbers::pi * std::round((value - mid) / (2.0 * std::numbers::pi));
            }
            const double margin = std::max(fixed_margin(name, norm(r)), 0.05 * (hi - lo));
            const double outside = std::max({0.0, lo - value, value - hi});
            const double excess = outside - margin;
            const std::string group = name.substr(0, name.rfind('_'));
            worst[group] = std::max(worst.count(group) ? worst[group] : 0.0, outside);
            if (excess > 0.0) {
                CAPTURE(name);
                CAPTURE(t);
                CAPTURE(value);
                CAPTURE(lo);
                CAPTURE(hi);
                CHECK(excess <= 0.0);
            }
        }
    }
    // For the record: the largest distance outside the tools' range, per kind of quantity
    // (0: always within it).
    std::ostringstream summary;
    for (const auto& [group, w] : worst) {
        summary << " " << group << " " << w << ";";
    }
    MESSAGE("orbital case " << c.id << " outside the tools' range by at most:" << summary.str());
}

} // namespace

TEST_CASE("NASA orbital check cases: translation") {
    run_case({"02", "iss"});
    run_case({"03_a", "iss", false, 4});
    run_case({"03_b", "iss", false, 8});
    run_case({"04", "iss", false, 0, true});
    run_case({"05_a", "iss", true});
    run_case({"05_b", "iss", true});
    run_case({"05_c", "iss", true});
    run_case({"07_a", "sphere", true, 4, true});
    run_case({"07_b", "sphere", true, 8, true});
}

TEST_CASE("NASA orbital check cases: manoeuvres") {
    Case c6c{"06_c", "cylinder"};
    c6c.force[1] = -29000.0;
    c6c.burn_start = 1000.0;
    c6c.burn_end = 1093.0;
    run_case(c6c);
    Case c6d{"06_d", "cylinder"};
    c6d.force[0] = 66400.0;
    c6d.burn_start = 1000.0;
    c6d.burn_end = 1048.0;
    run_case(c6d);
}

TEST_CASE("NASA orbital check cases: rotation") {
    run_case({"08_a", "iss"});
    run_case({"08_b", "iss"});
    for (const char* id : {"09_a", "09_b", "09_c", "09_d"}) {
        Case c{id, "iss"};
        c.moment[0] = 10.0;
        if (std::string(id) == "09_c" || std::string(id) == "09_d") {
            c.force[0] = 10.0;
        }
        c.burn_start = 1000.0;
        c.burn_end = 2000.0;
        run_case(c);
    }
    for (const char* id : {"10_a", "10_b", "10_c", "10_d"}) {
        Case c{id, "cylinder", std::string(id) == "10_c" || std::string(id) == "10_d"};
        c.gravity_gradient = true;
        run_case(c);
    }
}

#endif
