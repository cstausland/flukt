// Milestone 25: the Earth's magnetic field (IGRF-14, WMM2025), magnetic torque and the
// magnetometer.

#include <flukt/flukt.hpp>
#include <flukt/frames/earth.hpp>
#include <flukt/models/geomag.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double deg = std::numbers::pi / 180.0;

/// The field in nT, north-east-down at a geodetic point.
Vec3 ned_nT(GeomagModel model, double year, double lat_deg, double lon_deg, double alt_m) {
    const double lat = lat_deg * deg, lon = lon_deg * deg;
    const Vec3 fixed = geodetic_to_fixed({lat, lon, alt_m}, wgs84);
    return transpose_times(c_fixed_ned(lat, lon), geomagnetic_field(model, year, fixed)) * 1e9;
}

} // namespace

TEST_CASE("the WMM2025 gives NOAA's test values") {
    std::ifstream in(std::string(FLUKT_SOURCE_DIR) + "/tests/data/geomag/WMM2025_TestValues.txt");
    REQUIRE(in);
    std::string line;
    int rows = 0;
    double worst = 0.0;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream s(line);
        double year, alt_km, lat, lon, d, i, hh, x, y, z;
        s >> year >> alt_km >> lat >> lon >> d >> i >> hh >> x >> y >> z;
        const Vec3 b = ned_nT(GeomagModel::wmm2025, year, lat, lon, alt_km * 1000.0);
        CAPTURE(line);
        worst = std::max({worst, std::abs(b.x - x), std::abs(b.y - y), std::abs(b.z - z)});
        CHECK(std::abs(b.x - x) < 1e-3);
        CHECK(std::abs(b.y - y) < 1e-3);
        CHECK(std::abs(b.z - z) < 1e-3);
        ++rows;
    }
    MESSAGE("WMM2025 against NOAA's " << rows << " test values: within " << worst << " nT");
    CHECK(rows >= 12);
}

namespace {

/// A spacecraft at 500 km over the rotating Earth in 2026, six degrees of freedom, with a
/// magnetic field model.
json in_field(const std::string& model) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "integration_frame": "earth_inertial",
                 "epoch": "2026-03-01T06:00:00Z", "earth_orientation": "simple" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 50, "inertia": [2, 3, 4] },
            "initial_state": {
                "position": { "geodetic": { "latitude": 0.9, "longitude": -0.4, "altitude": 500000 } },
                "velocity": { "ned": [7600, 0, 0] },
                "attitude": { "euler": { "yaw": 0.3, "pitch": -0.2, "roll": 0.5 } },
                "angular_velocity": { "inertial": [0.01, -0.02, 0.03] } },
            "models": { "gravity": { "type": "point_mass" } },
            "integrator": { "rtol": 1e-11, "atol": 1e-9 }
        }
    })json");
    c["setup"]["models"]["magnetic"]["type"] = model;
    return c;
}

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

} // namespace

TEST_CASE("the magnetic field at the vehicle, in each frame") {
    Simulation sim = Simulation::from_config(in_field("igrf"));
    sim.advance_to(600.0);
    const Vec3 fixed = vec(sim.get_values("geo.position_fixed"));
    const double year = decimal_year(static_cast<int>(sim.get("time.year")), sim.get("time.day_of_year"));
    CHECK(year == doctest::Approx(2026.0 + (31 + 28 + 0.25 + 600.0 / 86400.0) / 365.0).epsilon(1e-12));
    const Vec3 b = geomagnetic_field(GeomagModel::igrf14, year, fixed);
    const Mat3 c_int_fixed = mat(sim.get_values("frame.c_int_fixed"));
    const Vec3 bi = vec(sim.get_values("magnetic.field"));
    CHECK(norm(bi - c_int_fixed * b) <= 1e-15 * norm(b) + 1e-18);
    const Vec3 ned = vec(sim.get_values("magnetic.field_ned"));
    CHECK(norm(mat(sim.get_values("frame.c_int_ned")) * ned - bi) <= 1e-15);
    CHECK(norm(mat(sim.get_values("body.c_int_body")) * vec(sim.get_values("magnetic.field_body")) - bi) <= 1e-15);
    CHECK(sim.get("magnetic.intensity") == doctest::Approx(norm(b)).epsilon(1e-14));
    CHECK(sim.get("magnetic.declination") == doctest::Approx(std::atan2(ned.y, ned.x)).epsilon(1e-14));
    CHECK(sim.get("magnetic.intensity") > 2e-5); // tens of microtesla at 500 km
    CHECK(sim.get("magnetic.intensity") < 6e-5);
}

TEST_CASE("a magnetic field needs a date, and WMM2025 its years") {
    json c = in_field("wmm");
    c["run"].erase("epoch");
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("run.epoch"));
    json d = in_field("wmm");
    d["run"]["epoch"] = "2024-06-01T00:00:00Z";
    d["setup"]["models"]["torquer"] = {{"type", "magnetic_dipole"}, {"dipole", {1, 0, 0}}};
    Simulation sim = Simulation::from_config(d);
    sim.advance_to(10.0);
    CHECK(sim.status().failed());
    CHECK(sim.status().message.find("WMM2025 is valid from 2025") != std::string::npos);
}

TEST_CASE("a dipole field, and the torque on a magnetic dipole") {
    json c = in_field("dipole");
    // A dipole along the Earth's axis, pointing south as the Earth's does.
    c["setup"]["models"]["magnetic"]["dipole"] = {0, 0, -7.7e22};
    c["setup"]["models"]["torquer"] = {{"type", "magnetic_dipole"}, {"dipole", {0.5, -1.0, 2.0}}};
    Simulation sim = Simulation::from_config(c);
    const Vec3 r = vec(sim.get_values("geo.position_fixed"));
    const double rn = norm(r);
    const Vec3 m{0, 0, -7.7e22};
    const Vec3 expected = (r / rn * (3 * dot(m, r / rn)) - m) * (1e-7 / (rn * rn * rn));
    const Mat3 c_int_fixed = mat(sim.get_values("frame.c_int_fixed"));
    CHECK(norm(vec(sim.get_values("magnetic.field")) - c_int_fixed * expected) <= 1e-15 * norm(expected));
    // North of the equator the field of a south-pointing dipole dips downwards, as the Earth's.
    CHECK(sim.get("magnetic.inclination") > 0.5);
    const Vec3 torque = vec(sim.get_values("torquer.moment"));
    CHECK(norm(torque - cross(Vec3{0.5, -1.0, 2.0}, vec(sim.get_values("magnetic.field_body")))) <= 1e-20);
}

TEST_CASE("a magnetometer measures the field with its soft and hard iron") {
    // Held still on the ground, so that the field does not change between samples.
    json c = in_field("igrf");
    c["setup"]["motion"] = "held";
    c["setup"]["initial_state"]["position"]["geodetic"]["altitude"] = 0;
    c["setup"]["initial_state"]["velocity"]["ned"] = {0, 0, 0};
    c["setup"]["controllers"]["mag"] = {
        {"type", "magnetometer"},   {"rate", 10},
        {"field_bias", {2e-7, -1e-7, 3e-7}},
        {"soft_iron", {1.02, 0.01, 0, 0.01, 0.98, 0, 0, 0, 1.0}}};
    Simulation sim = Simulation::from_config(c);
    sim.advance_to(5.0);
    const Vec3 truth = vec(sim.get_values("magnetic.field_body"));
    const Mat3 soft = Mat3::from_rows({1.02, 0.01, 0}, {0.01, 0.98, 0}, {0, 0, 1.0});
    const Vec3 expected = soft * truth + Vec3{2e-7, -1e-7, 3e-7};
    CHECK(norm(vec(sim.get_values("mag.field")) - expected) <= 1e-18);
    // With white noise, the samples scatter by its density over the root of the interval.
    c["setup"]["controllers"]["mag"] = {{"type", "magnetometer"}, {"rate", 10},
                                        {"field_noise_density", {1e-8, 1e-8, 1e-8}}};
    Simulation noisy = Simulation::from_config(c);
    double sum = 0.0, sum2 = 0.0;
    const int n = 3000;
    for (int i = 1; i <= n; ++i) {
        noisy.advance_to(i * 0.1);
        const double e = noisy.get_values("mag.field")[0] - noisy.get_values("magnetic.field_body")[0];
        sum += e;
        sum2 += e * e;
    }
    const double sd = std::sqrt(sum2 / n - (sum / n) * (sum / n));
    CHECK(sd == doctest::Approx(1e-8 / std::sqrt(0.1)).epsilon(0.05));
}
