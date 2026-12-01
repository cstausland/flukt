// Milestone 5 acceptance: NASA's atmospheric six-degree-of-freedom check cases (NASA/TM-2015-
// 218675). Flukt must stay within the range of the participating tools' results, widened by a
// margin per quantity: a fixed minimum, or 5 % of the tools' own range if that is larger. The
// reference data is in tests/data/nesc; see its README.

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

namespace {

constexpr double ft = 0.3048;
constexpr double slug = 14.593902937206364;
constexpr double deg = std::numbers::pi / 180.0;
// The gravitational parameter used by the check cases: 1.407644311e16 ft^3/s^2.
constexpr double mu = 14076443110000000.0 * ft * ft * ft;

struct Envelope {
    std::vector<std::string> names;
    std::vector<std::vector<double>> rows; // time, then (min, max) per name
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

/// A sphere or brick on the WGS-84 Earth with J2, as all these cases use.
json base_case(double altitude_ft, const std::vector<double>& inertia_slug_ft2) {
    json c = json::parse(R"({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_inertial" },
        "setup": {
            "initial_state": { "attitude": { "euler": { "yaw": 0, "pitch": 0, "roll": 0 } },
                               "angular_velocity": { "inertial": [0, 0, 0] } },
            "models": { "gravity": { "type": "j2", "j2": 0.00108262982, "radius": 6378137.0 } },
            "motion": "6dof",
            "integrator": { "rtol": 1e-11, "atol": 1e-9 },
            "record": { "nesc": { "every": 1.0, "variables": [
                "time", "geo.altitude", "geo.latitude", "geo.longitude",
                "body.yaw", "body.pitch", "body.roll", "state.angular_velocity",
                "geo.velocity_ned"] } },
            "stop": "time >= 30"
        }
    })");
    json& s = c["setup"];
    s["models"]["gravity"]["mu"] = mu;
    s["initial_state"]["position"]["geodetic"] = {
        {"latitude", 0.0}, {"longitude", 0.0}, {"altitude", altitude_ft * ft}};
    const double k = slug * ft * ft;
    s["vehicle"]["inertia"] = {inertia_slug_ft2[0] * k, inertia_slug_ft2[1] * k,
                               inertia_slug_ft2[2] * k};
    return c;
}

/// The sphere of cases 6 to 9: one slug, drag coefficient 0.1.
json sphere_case(double altitude_ft) {
    json c = base_case(altitude_ft, {3.6, 3.6, 3.6});
    json& s = c["setup"];
    s["vehicle"]["mass"] = 1.0 * slug;
    s["vehicle"]["reference_area"] = 0.1963495 * ft * ft;
    s["models"]["atmosphere"] = {{"type", "us1976"}};
    s["models"]["drag"] = {{"type", "drag_only"}, {"cd", 0.1}};
    return c;
}

/// Margins added to the tools' range, in the data's units.
const std::map<std::string, double> margins{
    {"altitudeMsl_ft", 0.01},
    {"latitude_deg", 1e-8},
    {"longitude_deg", 1e-8},
    {"eulerAngle_deg_Yaw", 0.02},
    {"eulerAngle_deg_Pitch", 0.02},
    {"eulerAngle_deg_Roll", 0.02},
    {"bodyAngularRateWrtEi_deg_s_Roll", 1e-4},
    {"bodyAngularRateWrtEi_deg_s_Pitch", 1e-4},
    {"bodyAngularRateWrtEi_deg_s_Yaw", 1e-4},
    {"feVelocity_ft_s_X", 1e-3},
    {"feVelocity_ft_s_Y", 1e-3},
    {"feVelocity_ft_s_Z", 1e-3},
};

void check_case(const std::string& number, const json& config) {
    const Envelope env =
        read_envelope(std::string(FLUKT_TEST_DATA_DIR) + "/nesc/atmos_" + number + ".csv");
    Simulation sim = Simulation::from_config(config);
    const RunStatus& status = sim.run();
    REQUIRE(status.finished());
    const Recording& r = sim.results("nesc");
    REQUIRE(r.rows() >= 31);

    // Our columns in the units of the data.
    std::map<std::string, std::vector<double>> ours;
    auto take = [&](const std::string& ref, const std::string& col, double scale) {
        std::vector<double> v;
        for (double x : r.column(col)) {
            v.push_back(x * scale);
        }
        ours[ref] = v;
    };
    take("altitudeMsl_ft", "geo.altitude", 1.0 / ft);
    take("latitude_deg", "geo.latitude", 1.0 / deg);
    take("longitude_deg", "geo.longitude", 1.0 / deg);
    take("eulerAngle_deg_Yaw", "body.yaw", 1.0 / deg);
    take("eulerAngle_deg_Pitch", "body.pitch", 1.0 / deg);
    take("eulerAngle_deg_Roll", "body.roll", 1.0 / deg);
    take("bodyAngularRateWrtEi_deg_s_Roll", "state.angular_velocity.x", 1.0 / deg);
    take("bodyAngularRateWrtEi_deg_s_Pitch", "state.angular_velocity.y", 1.0 / deg);
    take("bodyAngularRateWrtEi_deg_s_Yaw", "state.angular_velocity.z", 1.0 / deg);
    take("feVelocity_ft_s_X", "geo.velocity_ned.x", 1.0 / ft);
    take("feVelocity_ft_s_Y", "geo.velocity_ned.y", 1.0 / ft);
    take("feVelocity_ft_s_Z", "geo.velocity_ned.z", 1.0 / ft);
    const std::vector<double>& times = r.column("time");

    // The worst excess beyond the range, as a multiple of the margin, per quantity.
    std::map<std::string, std::pair<double, double>> worst; // ratio, time
    for (const auto& row : env.rows) {
        const double t = row[0];
        std::size_t i = 0;
        while (i < times.size() && std::abs(times[i] - t) > 1e-9) {
            ++i;
        }
        REQUIRE(i < times.size());
        for (std::size_t k = 0; k < env.names.size(); ++k) {
            const std::string& name = env.names[k];
            const double lo = row[1 + 2 * k], hi = row[2 + 2 * k];
            if (std::isnan(lo) || !ours.count(name)) {
                continue;
            }
            double x = ours[name][i];
            if (name == "eulerAngle_deg_Yaw" || name == "eulerAngle_deg_Roll" ||
                name == "longitude_deg") {
                x -= 360.0 * std::round((x - 0.5 * (lo + hi)) / 360.0);
            }
            // The margin grows with the tools' own disagreement: 5 % of their range, at least
            // the fixed margin of the quantity.
            const double margin = std::max(margins.at(name), 0.05 * (hi - lo));
            const double excess = std::max({0.0, lo - x, x - hi});
            const double ratio = excess / margin;
            if (ratio > worst[name].first) {
                worst[name] = {ratio, t};
            }
        }
    }
    std::ostringstream summary;
    std::size_t outside = 0;
    for (const auto& entry : worst) {
        const auto& name = entry.first;
        const auto& w = entry.second;
        CAPTURE(number);
        CAPTURE(name);
        CAPTURE(w.second);
        CHECK(w.first <= 1.0);
        if (w.first > 0.0) {
            ++outside;
            summary << " " << name << " " << w.first << " (t = " << w.second << ");";
        }
    }
    MESSAGE("case " << number << ": " << outside
                    << " quantities outside the tools' range, by at most these fractions of their"
                       " margins:"
                    << summary.str());
}

} // namespace

TEST_CASE("NASA check case 1: dropped sphere without drag") {
    check_case("01", base_case(30000.0, {3.6, 3.6, 3.6}));
}

TEST_CASE("NASA check case 2: tumbling brick without damping") {
    json c = base_case(30000.0, {0.001894220, 0.006211019, 0.007194665});
    c["setup"]["initial_state"]["angular_velocity"]["inertial"] = {10 * deg, 20 * deg, 30 * deg};
    check_case("02", c);
}

TEST_CASE("NASA check case 3: tumbling brick with aerodynamic damping") {
    json c = base_case(30000.0, {0.001894220, 0.006211019, 0.007194665});
    json& s = c["setup"];
    s["initial_state"]["angular_velocity"]["inertial"] = {10 * deg, 20 * deg, 30 * deg};
    s["models"]["atmosphere"] = {{"type", "us1976"}};
    // Damping moments q S l (C l w / (2 V)) = 0.25 rho V S l^2 C w, with l = 1/3 ft for roll and
    // yaw, 2/3 ft for pitch, and all damping coefficients -1. Defined entirely in the
    // configuration, with the generic moment model.
    s["variables"] = {{"area", 0.22222 * ft * ft},
                      {"span", ft / 3.0},
                      {"chord", 2.0 * ft / 3.0},
                      {"k", "0.25 * atmosphere.density * aero.airspeed * area"}};
    s["models"]["damping"] = {{"type", "moment"},
                              {"frame", "body"},
                              {"components",
                               {"-k * span^2 * body.angular_velocity_earth.x",
                                "-k * chord^2 * body.angular_velocity_earth.y",
                                "-k * span^2 * body.angular_velocity_earth.z"}}};
    check_case("03", c);
}

TEST_CASE("NASA check case 6: dropped sphere with drag") {
    check_case("06", sphere_case(30000.0));
}

TEST_CASE("NASA check case 7: dropped sphere in a steady wind") {
    json c = sphere_case(30000.0);
    c["setup"]["models"]["wind"] = {{"type", "ned"}, {"components", {0.0, 20.0 * ft, 0.0}}};
    check_case("07", c);
}

TEST_CASE("NASA check case 8: dropped sphere in a wind shear") {
    json c = sphere_case(30000.0);
    // East wind from 70 ft/s at the drop altitude to -20 ft/s at the ground, linear in altitude.
    char east[160];
    std::snprintf(east, sizeof east, "%.17g + (%.17g) * (geo.altitude - %.17g) / (0 - %.17g)",
                  70.0 * ft, -90.0 * ft, 30000.0 * ft, 30000.0 * ft);
    c["setup"]["models"]["wind"] = {{"type", "ned"}, {"components", {0.0, east, 0.0}}};
    check_case("08", c);
}

TEST_CASE("NASA check case 9: sphere fired eastward along the equator") {
    json c = sphere_case(0.0);
    json& s = c["setup"]["initial_state"];
    s["velocity"]["ned"] = {0.0, 1000.0 * ft, -1000.0 * ft};
    s["attitude"]["euler"] = {{"yaw", 90 * deg}, {"pitch", 0}, {"roll", 0}};
    s["angular_velocity"]["inertial"] = {0.0, -0.004178073 * deg, 0.0};
    check_case("09", c);
}

/// A spherical Earth of the check cases' radius (Table 73), turning or not.
json spherical_earth(json c, bool rotating) {
    c["run"]["central_body"] = {{"name", "earth"},
                                {"equatorial_radius", 6371007.1809},
                                {"flattening", 0.0},
                                {"mu", mu},
                                {"rotation_rate", rotating ? 7.292115e-5 : 0.0}};
    c["setup"]["models"]["gravity"] = {{"type", "point_mass"}, {"mu", mu}};
    return c;
}

/// Cases 4 and 5 drop the sphere spinning at 10, 20 and 30 deg/s about its body axes.
json spinning_sphere(bool rotating) {
    json c = spherical_earth(sphere_case(30000.0), rotating);
    c["setup"]["initial_state"]["angular_velocity"]["inertial"] = {10 * deg, 20 * deg, 30 * deg};
    return c;
}

TEST_CASE("NASA check case 4: dropped sphere over a non-rotating spherical Earth") {
    check_case("04", spinning_sphere(false));
}

TEST_CASE("NASA check case 5: dropped sphere over a rotating spherical Earth") {
    check_case("05", spinning_sphere(true));
}

TEST_CASE("NASA check case 10: sphere fired northward along the prime meridian") {
    json c = sphere_case(0.0);
    json& s = c["setup"]["initial_state"];
    s["velocity"]["ned"] = {1000.0 * ft, 0.0, -1000.0 * ft};
    s["angular_velocity"] = {{"earth", {0.0, 0.0, 0.0}}};
    check_case("10", c);
}
