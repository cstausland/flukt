// Milestone 25: SGP4/SDP4 against Vallado's verification cases.

#include <flukt/flukt.hpp>
#include <flukt/models/sgp4.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

namespace {

std::vector<std::string> lines_of(const std::string& path) {
    std::ifstream in(path);
    REQUIRE(in.good());
    std::vector<std::string> out;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        out.push_back(line);
    }
    return out;
}

} // namespace

TEST_CASE("SGP4 and SDP4 reproduce Vallado's verification output") {
    // tests/data/sgp4: Vallado's 33 test TLEs (SGP4-VER.TLE), each with the times to propagate
    // to, and the output of Vallado's C++ code for them (tcppver.out). As python-sgp4 checks
    // itself, positions and velocities to 2e-7 km and km/s, and the cases that stop with an
    // error stop with the same one.
    const std::string dir = std::string(FLUKT_TEST_DATA_DIR) + "/sgp4/";
    const std::vector<std::string> tle = lines_of(dir + "SGP4-VER.TLE");
    const std::vector<std::string> out = lines_of(dir + "tcppver.out");
    // The expected rows of each satellite, in order.
    std::vector<std::vector<std::vector<double>>> expected;
    for (const std::string& line : out) {
        if (line.find("xx") != std::string::npos) {
            expected.emplace_back();
            continue;
        }
        std::istringstream s(line);
        std::vector<double> row(7);
        for (double& x : row) {
            s >> x;
        }
        expected.back().push_back(row);
    }
    std::vector<int> errors;
    double worst_r = 0.0, worst_v = 0.0;
    std::size_t sat = 0;
    int rows = 0;
    for (std::size_t i = 0; i + 1 < tle.size(); ++i) {
        if (tle[i].empty() || tle[i][0] != '1') {
            continue;
        }
        const std::string& l1 = tle[i];
        const std::string& l2 = tle[i + 1];
        CAPTURE(l1);
        const Sgp4 s(l1.substr(0, 69), l2.substr(0, 69));
        std::istringstream times(l2.substr(69));
        double start = 0.0, stop = 0.0, step = 0.0;
        times >> start >> stop >> step;
        REQUIRE(sat < expected.size());
        const auto& want = expected[sat++];
        std::size_t k = 0;
        auto compare = [&](double t, const Sgp4::State& st) {
            REQUIRE(k < want.size());
            const std::vector<double>& w = want[k++];
            CHECK(std::abs(w[0] - t) < 1e-6);
            const double dr = std::max({std::abs(st.position.x / 1000 - w[1]),
                                        std::abs(st.position.y / 1000 - w[2]),
                                        std::abs(st.position.z / 1000 - w[3])});
            const double dv = std::max({std::abs(st.velocity.x / 1000 - w[4]),
                                        std::abs(st.velocity.y / 1000 - w[5]),
                                        std::abs(st.velocity.z / 1000 - w[6])});
            worst_r = std::max(worst_r, dr);
            worst_v = std::max(worst_v, dv);
            CHECK(dr < 2e-7);
            CHECK(dv < 2e-7);
            ++rows;
        };
        const Sgp4::State first = s.at(0.0);
        if (first.error != 0 && !std::isfinite(first.position.x)) {
            errors.push_back(first.error);
            continue;
        }
        compare(0.0, first);
        bool failed = false;
        double t = start;
        while (t <= stop) {
            if (t == 0.0 && start == 0.0) {
                t += step;
                continue;
            }
            const Sgp4::State st = s.at(t);
            if (st.error != 0) {
                errors.push_back(st.error);
                failed = true;
                break;
            }
            compare(t, st);
            t += step;
        }
        if (!failed && t - stop < step - 1e-6) {
            const Sgp4::State st = s.at(stop);
            if (st.error != 0) {
                errors.push_back(st.error);
            } else {
                compare(stop, st);
            }
        }
    }
    MESSAGE("SGP4 against Vallado's output: " << sat << " satellites, " << rows
                                               << " states, positions within " << worst_r * 1000
                                               << " m, velocities within " << worst_v * 1000
                                               << " m/s");
    CHECK(sat == 33);
    CHECK(errors == std::vector<int>{1, 1, 6, 6, 4, 3, 6});
}

TEST_CASE("a TLE that is not one is refused with a reason") {
    CHECK_THROWS_WITH(Sgp4("1 00005U", "2 00005"), doctest::Contains("two lines"));
    const std::string l1 = "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753";
    const std::string l2 = "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.8241x157413667";
    CHECK_THROWS_WITH(Sgp4(l1, l2), doctest::Contains("mean motion"));
    const std::string other = "2 00006  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667";
    CHECK_THROWS_WITH(Sgp4(l1, other), doctest::Contains("catalogue number"));
    CHECK_NOTHROW(Sgp4(l1, "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667"));
}

#if FLUKT_WITH_ERFA
TEST_CASE("TEME to the Earth-fixed frame, as in Vallado's example") {
    // Vallado, Crawford, Hujsak and Kelso (2006), the example of their section on coordinate
    // frames: a state in TEME on 2004 April 6, 07:51:28.386009 UTC, with UT1 - UTC, the length
    // of day and the polar motion of that day.
    constexpr double arcsec = std::numbers::pi / (180.0 * 3600.0);
    FrameSetup f;
    f.epoch = Epoch::parse("2004-04-06T07:51:28.386009Z");
    BodyOrientation::Settings s;
    s.mode = OrientationMode::full;
    s.data.ut1_minus_utc = {-0.4399619};
    s.data.lod = {0.0015563};
    s.data.x = {-0.140682 * arcsec};
    s.data.y = {0.333309 * arcsec};
    f.orientation = std::make_shared<BodyOrientation>(s, f.epoch, earth_rotation_rate);
    Vec3 r{5094180.16210, 6127644.65950, 6380344.53270};
    Vec3 v{-4746.131487, 785.818041, 5531.931288};
    teme_to_fixed(f, 0.0, r, v);
    // Skyfield 1.55's TEME_to_ITRF, with the same UT1 and polar motion, agrees to 0.07 mm. Its
    // Earth turns at the rate of the sidereal time alone, which the length of day slows here by
    // 1.8e-8: 1e-5 m/s of the velocity.
    CHECK(norm(r - Vec3{-1033479.3915067, 7901295.2742808, 6380356.5957511}) < 1e-4);
    CHECK(norm(v - Vec3{-3225.6364506, -2872.4514441, 5531.9244463}) < 1.2e-5);
    // The paper's own numbers: 9 mm and 6e-5 m/s from both.
    CHECK(norm(r - Vec3{-1033479.3830, 7901295.2754, 6380356.5958}) < 0.01);
    CHECK(norm(v - Vec3{-3225.636520, -2872.451450, 5531.924446}) < 1e-4);
}
#endif

namespace {

json orbit_config() {
    return json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth" },
        "setup": {
            "vehicle": { "mass": 100 },
            "initial_state": { "orbit": { "semi_major_axis": 7000000, "eccentricity": 0.1,
                                          "inclination": 0.9, "right_ascension": 0.3,
                                          "argument_of_periapsis": 0.5, "mean_anomaly": 2.0 } },
            "models": { "gravity": { "type": "point_mass" } }
        }
    })json");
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

/// Satellite 00005 of Vallado's cases (Vanguard 1) and a run a day after its epoch, with Earth
/// orientation data, in the given integration frame.
json tle_config(const std::string& frame) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "epoch": "2000-06-28T12:00:00Z" },
        "setup": {
            "motion": "6dof",
            "vehicle": { "mass": 100, "inertia": [10, 10, 10] },
            "initial_state": {
                "tle": ["1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753",
                        "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667"],
                "attitude": { "lvlh": { "yaw": 0, "pitch": 0, "roll": 0 } } },
            "models": { "gravity": { "type": "point_mass" } }
        }
    })json");
    c["run"]["integration_frame"] = frame;
    c["setup"]["models"]["vanguard"] = {{"type", "sgp4"},
                                        {"tle", c["setup"]["initial_state"]["tle"]}};
    if (has_time_scales()) {
        c["run"]["earth_orientation"] = {
            {"mode", "full"},
            {"data", {{"ut1_minus_utc", 0.25}, {"lod", 0.001}, {"x", 0.12}, {"y", 0.35}}}};
    }
    return c;
}

} // namespace

TEST_CASE("orbital elements give the orbit they describe") {
    Simulation sim = Simulation::from_config(orbit_config());
    CHECK(sim.get("orbit.semi_major_axis") == doctest::Approx(7e6).epsilon(1e-13));
    CHECK(sim.get("orbit.eccentricity") == doctest::Approx(0.1).epsilon(1e-13));
    CHECK(sim.get("orbit.inclination") == doctest::Approx(0.9).epsilon(1e-13));
    // The distance at the mean anomaly: r = a (1 - e cos E), E - e sin E = M.
    double e_anomaly = 2.0;
    for (int i = 0; i < 50; ++i) {
        e_anomaly = 2.0 + 0.1 * std::sin(e_anomaly);
    }
    const Vec3 r = vec(sim.get_values("state.position"));
    const Vec3 v = vec(sim.get_values("state.velocity"));
    CHECK(norm(r) == doctest::Approx(7e6 * (1.0 - 0.1 * std::cos(e_anomaly))).epsilon(1e-13));
    // The orbit's normal: from the inclination and the node.
    const Vec3 h = cross(r, v) / norm(cross(r, v));
    CHECK(norm(h - Vec3{std::sin(0.9) * std::sin(0.3), -std::sin(0.9) * std::cos(0.3), std::cos(0.9)}) < 1e-14);
    // The periapsis direction, from the eccentricity vector: the node turned by w in the plane.
    const Vec3 ev = cross(v, cross(r, v)) / earth_mu - r / norm(r);
    const Vec3 node{std::cos(0.3), std::sin(0.3), 0.0};
    CHECK(dot(ev, node) / norm(ev) == doctest::Approx(std::cos(0.5)).epsilon(1e-12));

    // A hyperbola, by its true anomaly.
    json c = orbit_config();
    c["setup"]["initial_state"]["orbit"] = {{"semi_major_axis", -2e7}, {"eccentricity", 1.5},
                                            {"inclination", 0.2}, {"true_anomaly", 0.7}};
    Simulation hyper = Simulation::from_config(c);
    CHECK(hyper.get("orbit.semi_major_axis") == doctest::Approx(-2e7).epsilon(1e-13));
    CHECK(hyper.get("orbit.eccentricity") == doctest::Approx(1.5).epsilon(1e-13));
    CHECK(norm(vec(hyper.get_values("state.position"))) ==
          doctest::Approx(2e7 * (1.5 * 1.5 - 1.0) / (1.0 + 1.5 * std::cos(0.7))).epsilon(1e-13));
    // And by its mean anomaly: M = e sinh H - H.
    c["setup"]["initial_state"]["orbit"].erase("true_anomaly");
    c["setup"]["initial_state"]["orbit"]["mean_anomaly"] = 1.3;
    Simulation by_mean = Simulation::from_config(c);
    double big_h = 1.0;
    for (int i = 0; i < 100; ++i) {
        big_h -= (1.5 * std::sinh(big_h) - big_h - 1.3) / (1.5 * std::cosh(big_h) - 1.0);
    }
    CHECK(norm(vec(by_mean.get_values("state.position"))) ==
          doctest::Approx(2e7 * (1.5 * std::cosh(big_h) - 1.0)).epsilon(1e-13));

    // What is not an orbit is refused.
    auto refused = [](const json& orbit, const char* text) {
        json bad = orbit_config();
        bad["setup"]["initial_state"]["orbit"] = orbit;
        CHECK_THROWS_WITH((void)Simulation::from_config(bad), doctest::Contains(text));
    };
    refused({{"semi_major_axis", 7e6}, {"eccentricity", 1.0}, {"true_anomaly", 0}}, "parabola");
    refused({{"semi_major_axis", -7e6}, {"eccentricity", 0.5}, {"true_anomaly", 0}}, "positive");
    refused({{"semi_major_axis", 7e6}, {"true_anomaly", 0}, {"mean_anomaly", 0}}, "one of");
    refused({{"semi_major_axis", -2e7}, {"eccentricity", 1.5}, {"true_anomaly", 2.5}}, "does not reach");
    json both = orbit_config();
    both["setup"]["initial_state"]["position"] = {{"geodetic", {{"latitude", 0}, {"longitude", 0}}}};
    CHECK_THROWS_WITH((void)Simulation::from_config(both), doctest::Contains("either"));
}

TEST_CASE("a TLE starts the vehicle where the sgp4 model puts the object") {
    for (const char* frame : {"earth_inertial", "earth_fixed"}) {
        CAPTURE(frame);
        Simulation sim = Simulation::from_config(tle_config(frame));
        // The same TLE, the same conversion: the vehicle starts on the object.
        CHECK(sim.get("vanguard.range") < 1e-6);
        CHECK(norm(vec(sim.get_values("vanguard.relative_velocity"))) < 1e-9);
        CHECK(sim.get("vanguard.time_since_epoch") ==
              doctest::Approx((1.5 - 0.78495062) * 86400.0).epsilon(1e-9));
        // Vanguard 1's orbit: 10.8 revolutions a day, eccentricity 0.186, inclined 34 degrees.
        CHECK(sim.get("orbit.eccentricity") == doctest::Approx(0.186).epsilon(0.01));
        CHECK(sim.get("orbit.inclination") == doctest::Approx(34.27 * std::numbers::pi / 180).epsilon(0.002));
        // Flown with a point mass, the vehicle drifts from SGP4's object, which J2 moves.
        sim.advance_to(3600.0);
        CHECK(sim.get("vanguard.range") > 100.0);
        CHECK(sim.get("vanguard.range") < 1e5);
        const Vec3 d = vec(sim.get_values("vanguard.relative_position"));
        CHECK(norm(vec(sim.get_values("vanguard.direction_body")) -
                   transpose_times(mat(sim.get_values("body.c_int_body")), d / norm(d))) < 1e-12);
    }
}

TEST_CASE("an object that SGP4 loses as it decays stops the run with SGP4's reason") {
    const std::string l1 = "1 28350U 04020A   06167.21788666  .16154492  76267-5  18678-3 0  8894";
    const std::string l2 = "2 28350  64.9977 345.6130 0024870 260.7578  99.9590 16.47856722116490";
    // When SGP4 gives up on it.
    double minutes = 0.0;
    const Sgp4 tle(l1, l2);
    while (tle.at(minutes).error == 0) {
        minutes += 1.0;
    }
    REQUIRE(minutes < 2880.0);
    json c = tle_config("earth_inertial");
    c["run"]["epoch"] = "2006-06-16T05:13:45Z";
    c["run"].erase("earth_orientation");
    c["setup"]["models"]["vanguard"]["tle"] = {l1, l2};
    Simulation sim = Simulation::from_config(c);
    sim.advance_to(minutes * 60.0 + 600.0);
    CHECK(sim.status().failed());
    CHECK_MESSAGE(sim.status().message.find("model 'vanguard': SGP4: the mean eccentricity is out of range") != std::string::npos, sim.status().message);
}
