// Milestone 15: JPL's ephemerides and the Moon's orientation, read from NAIF's binary files, against
// SPICE (tests/data/jpl: extracts of de440s.bsp and moon_pa_de440_200625.bpc, and SPICE's values).

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>

using namespace flukt;

namespace {

const std::string folder = std::string(FLUKT_TEST_DATA_DIR) + "/jpl";

std::string read(const std::string& name) {
    std::ifstream in(folder + "/" + name, std::ios::binary);
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return s.str();
}

const json& reference() {
    static const json ref = json::parse(read("jpl_reference.json"));
    return ref;
}

Vec3 vec(const json& v) {
    return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

Mat3 matrix(const json& m) {
    Mat3 out;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            out(r, c) = m[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)].get<double>();
        }
    }
    return out;
}

double largest(const Mat3& a, const Mat3& b) {
    double worst = 0.0;
    for (std::size_t k = 0; k < 9; ++k) {
        worst = std::max(worst, std::abs(a.m[k] - b.m[k]));
    }
    return worst;
}

const std::map<std::string, int> ids{{"sun", 10},    {"mercury", 199}, {"venus", 299},
                                     {"earth", 399}, {"moon", 301},    {"mars", 4},
                                     {"jupiter", 5}, {"saturn", 6},    {"uranus", 7},
                                     {"neptune", 8}};

/// The rotation from the ICRF to the Moon's principal axes at et.
Mat3 principal_axes(const JplOrientation& pck, double et) {
    double a[3], r[3], acc[3];
    pck.angles(31008, et, a, r, acc);
    return frame_rotation_z(a[2]) * frame_rotation_x(a[1]) * frame_rotation_z(a[0]);
}

/// The rotation from the Moon's principal axes to its mean-Earth frame (NAIF's
/// moon_de440_250416.tf).
Mat3 mean_earth_from_principal_axes() {
    constexpr double arcsecond = std::numbers::pi / (180.0 * 3600.0);
    return transpose(frame_rotation_z(67.8526 * arcsecond) * frame_rotation_y(78.6944 * arcsecond) *
                     frame_rotation_x(0.2785 * arcsecond));
}

} // namespace

TEST_CASE("positions read from JPL's DE440 agree with SPICE") {
    const JplEphemeris eph(read("de440s_extract.bsp"), "de440s_extract.bsp");
    double worst_position = 0.0, worst_velocity = 0.0, worst_relative = 0.0;
    for (const json& c : reference().at("states")) {
        double s[6];
        eph.state(ids.at(c.at("body").get<std::string>()), ids.at(c.at("center").get<std::string>()),
                  c.at("et").get<double>(), s);
        const Vec3 p = Vec3{s[0], s[1], s[2]} * 1000.0;
        const Vec3 v = Vec3{s[3], s[4], s[5]} * 1000.0;
        worst_position = std::max(worst_position, norm(p - vec(c.at("position"))));
        worst_relative = std::max(worst_relative, norm(p - vec(c.at("position"))) / norm(p));
        worst_velocity = std::max(worst_velocity, norm(v - vec(c.at("velocity"))));
    }
    MESSAGE("DE440 against SPICE: positions within " << worst_position << " m, velocities within "
                                                     << worst_velocity << " m/s");
    // The same Chebyshev polynomials: only rounding remains, a few 1e-16 of the distance (1 mm
    // at Neptune's).
    CHECK(worst_relative < 1e-15);
    CHECK(worst_position < 5e-3);
    CHECK(worst_velocity < 1e-9);
    // Outside the extract's windows, and for bodies it lacks.
    double s[6];
    CHECK_THROWS_WITH((void)eph.state(301, 399, 0.0, s), doctest::Contains("does not cover"));
    CHECK_THROWS_WITH((void)eph.state(599, 10, 7.8e8, s), doctest::Contains("has no body 599"));
}

TEST_CASE("the Moon's orientation read from JPL's file agrees with SPICE") {
    const JplOrientation pck(read("moon_pa_de440_extract.bpc"), "moon_pa_de440_extract.bpc");
    CHECK(pck.frames() == std::vector<int>{31008});
    const Mat3 me = mean_earth_from_principal_axes();
    CHECK(largest(me, matrix(reference().at("principal_axes_to_mean_earth"))) < 1e-15);
    double worst = 0.0;
    for (const json& o : reference().at("orientation")) {
        const double et = o.at("et").get<double>();
        Mat3 r = principal_axes(pck, et);
        if (o.at("frame") == "mean_earth") {
            r = me * r;
        }
        worst = std::max(worst, largest(r, matrix(o.at("matrix"))));
    }
    MESSAGE("the Moon's orientation against SPICE: matrices within " << worst);
    // The rotation angle has grown to some 2000 rad since 2000, so rounding in the sums of the
    // polynomials (SPICE sums them in another order) reaches 1e-12 rad: 2 mm at the surface.
    CHECK(worst < 1e-11);
}

// These need ERFA's time scales: TDB dates and the conversion from UTC.
#if FLUKT_WITH_ERFA

TEST_CASE("a flight takes the positions of the Sun, the Moon and the planets from a JPL file") {
    // The positions at the start against those read directly, at the epoch's TDB date.
    Simulation sim = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "earth", "epoch": "2027-06-01T12:00:00Z",
                 "ephemerides": "de440s_extract.bsp" },
        "setup": {
            "initial_state": { "position": { "cartesian": [7e6, 0, 0], "frame": "inertial" },
                               "velocity": { "cartesian": [0, 7.5e3, 0], "frame": "inertial" } },
            "vehicle": { "mass": 1 },
            "models": { "gravity": { "type": "point_mass" },
                        "sun": { "type": "third_body", "body": "sun" },
                        "moon": { "type": "third_body", "body": "moon" },
                        "jupiter": { "type": "third_body", "body": "jupiter" } },
            "stop": "time >= 60"
        }
    })",
                                           folder);
    const JplEphemeris eph(read("de440s_extract.bsp"), "x");
    const Epoch epoch = Epoch::parse("2027-06-01T12:00:00Z");
    const JulianDate tdb = from_tai(epoch.tai, TimeScale::tdb);
    const double et = ((tdb.day - 2451545.0) + tdb.fraction) * 86400.0;
    for (const auto& entry : std::map<std::string, int>{{"sun", 10}, {"moon", 301},
                                                              {"jupiter", 5}}) {
        const auto& model = entry.first;
        const auto& id = entry.second;
        CAPTURE(model);
        double s[6];
        eph.state(id, 399, et, s);
        const std::vector<double> p = sim.get_values(model + ".position");
        const Vec3 expected = Vec3{s[0], s[1], s[2]} * 1000.0;
        CHECK(norm(Vec3{p[0], p[1], p[2]} - expected) < 1e-6 * norm(expected));
    }
    // After the window of the extract, the flight fails with the file's message.
    Simulation late = Simulation::from_text(R"({
        "format_version": 1,
        "run": { "central_body": "earth", "epoch": "2027-06-07T22:00:00Z",
                 "ephemerides": "de440s_extract.bsp" },
        "setup": {
            "initial_state": { "position": { "cartesian": [7e6, 0, 0], "frame": "inertial" },
                               "velocity": { "cartesian": [0, 7.5e3, 0], "frame": "inertial" } },
            "vehicle": { "mass": 1 },
            "models": { "gravity": { "type": "point_mass" },
                        "moon": { "type": "third_body", "body": "moon" } },
            "stop": "time >= 3456000"
        }
    })",
                                            folder);
    const RunStatus& status = late.run();
    CHECK(status.failed());
    CHECK(status.message.find("does not cover") != std::string::npos);
}

TEST_CASE("the Moon turns as JPL's file says") {
    // The first time of the third window of the reference is 01:00 TDB on 29 August 2024.
    const json& ref = reference();
    const json* pa = nullptr;
    const json* me = nullptr;
    constexpr double et0 = 778'165'200.0; // TDB seconds since J2000.0
    for (const json& o : ref.at("orientation")) {
        if (std::abs(o.at("et").get<double>() - et0) < 1e-3) {
            (o.at("frame") == "principal_axes" ? pa : me) = &o;
        }
    }
    REQUIRE(pa != nullptr);
    REQUIRE(me != nullptr);
    for (const char* frame : {"principal_axes", "mean_earth"}) {
        for (const char* mode : {"full", "frozen"}) {
            CAPTURE(frame);
            CAPTURE(mode);
            Simulation sim = Simulation::from_text(std::string(R"({
                "format_version": 1,
                "run": { "central_body": "moon", "epoch": "2024-08-29T01:00:00 TDB",
                         "orientation": { "mode": ")") + mode + R"(",
                                          "file": "moon_pa_de440_extract.bpc",
                                          "frame": ")" + frame + R"(" } },
                "setup": {
                    "initial_state": { "position": { "cartesian": [2e6, 0, 0] },
                                       "velocity": { "cartesian": [0, 1.5e3, 0] } },
                    "vehicle": { "mass": 1 },
                    "models": { "gravity": { "type": "point_mass" } },
                    "stop": "time >= 60"
                }
            })",
                                                   folder);
            const json& o = std::string(frame) == "mean_earth" ? *me : *pa;
            const Mat3 c = Mat3::load(sim.get_values("frame.c_inertial_fixed").data());
            CHECK(largest(transpose(c), matrix(o.at("matrix"))) < 1e-11);
            const std::vector<double> w = sim.get_values("frame.angular_velocity");
            const Vec3 expected = vec(o.at("angular_velocity"));
            // The frozen mode keeps the pole of the epoch and turns at the rate of the third
            // angle there, so it lacks the pole's own motion: 1e-3 of the rate.
            const double allowed = std::string(mode) == "full" ? 1e-12 : 2e-3 * norm(expected);
            CHECK(norm(Vec3{w[0], w[1], w[2]} - expected) < allowed);
        }
    }
}

#endif // FLUKT_WITH_ERFA

TEST_CASE("mistakes with JPL files give clear messages") {
    auto fails = [](const std::string& run, const std::string& message) {
        CAPTURE(run);
        const std::string text = R"({ "format_version": 1, "run": )" + run + R"(,
            "setup": { "initial_state": { "position": { "cartesian": [7e6, 0, 0] } },
                       "vehicle": { "mass": 1 }, "stop": "time >= 1" } })";
        CHECK_THROWS_WITH((void)Simulation::from_text(text, folder), doctest::Contains(message));
    };
    fails(R"({ "ephemerides": "moon_pa_de440_extract.bpc" })", "not an SPK file");
    fails(R"({ "ephemerides": "no_such_file.bsp" })", "flukt download");
    fails(R"({ "central_body": "moon", "epoch": "2024-09-01T00:00:00Z",
               "orientation": { "file": "de440s_extract.bsp" } })",
          "not a binary PCK file");
    fails(R"({ "epoch": "2024-09-01T00:00:00Z",
               "orientation": { "file": "moon_pa_de440_extract.bpc" } })",
          "for the Moon");
    fails(R"({ "central_body": "moon", "epoch": "2024-09-01T00:00:00Z",
               "orientation": { "frame": "mean_earth" } })",
          "give the \"file\" too");
    fails(R"({ "central_body": "moon", "epoch": "2024-09-01T00:00:00Z",
               "orientation": { "file": "moon_pa_de440_extract.bpc", "frame": "mean-earth" } })",
          "Did you mean");
    fails(R"({ "central_body": "moon", "epoch": "2030-01-01T00:00:00Z",
               "orientation": { "file": "moon_pa_de440_extract.bpc" } })",
          "does not cover");
}

TEST_CASE("a file that is not next to the configuration is found in the data folder") {
    // FLUKT_DATA names the folder of the extracts; the configuration names the file alone.
#ifdef _WIN32
    REQUIRE(_putenv_s("FLUKT_DATA", folder.c_str()) == 0);
#else
    REQUIRE(setenv("FLUKT_DATA", folder.c_str(), 1) == 0);
#endif
    const std::string text = R"({ "format_version": 1,
        "run": { "epoch": "2027-06-01T12:00:00Z", "ephemerides": "de440s_extract.bsp" },
        "setup": { "initial_state": { "position": { "cartesian": [7e6, 0, 0] } },
                   "vehicle": { "mass": 1 },
                   "models": { "moon": { "type": "third_body", "body": "moon" } },
                   "stop": "time >= 1" } })";
    CHECK_NOTHROW((void)Simulation::from_text(text, std::string(FLUKT_SOURCE_DIR)));
#ifdef _WIN32
    REQUIRE(_putenv_s("FLUKT_DATA", "") == 0);
#else
    REQUIRE(unsetenv("FLUKT_DATA") == 0);
#endif
    CHECK_THROWS_WITH((void)Simulation::from_text(text, std::string(FLUKT_SOURCE_DIR)),
                      doctest::Contains("FLUKT_DATA names no data folder"));
}
