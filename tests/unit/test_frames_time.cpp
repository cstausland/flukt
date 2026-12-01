// Milestone 9: time scales and Earth orientation, against ERFA's own test values and Astropy.

#include <flukt/flukt.hpp>
#include <flukt/sim/config.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace flukt;

namespace {

constexpr double arcsecond = std::numbers::pi / (180.0 * 3600.0);

/// Seconds between two dates of the same scale, whatever the split of their two parts.
[[maybe_unused]] double seconds_between(const JulianDate& a, const JulianDate& b) {
    return a.seconds_since(b);
}

[[maybe_unused]] JulianDate jd(const json& pair) {
    return {pair[0].get<double>(), pair[1].get<double>()};
}

[[maybe_unused]] Vec3 vec(const json& v) {
    return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

/// The rotation vector of a rotation matrix close to the identity.
[[maybe_unused]] Vec3 rotation_vector(const Mat3& r) {
    const Vec3 s{0.5 * (r(2, 1) - r(1, 2)), 0.5 * (r(0, 2) - r(2, 0)), 0.5 * (r(1, 0) - r(0, 1))};
    const double sine = norm(s);
    return sine > 0.0 ? s * (std::asin(sine) / sine) : Vec3{};
}

/// The largest difference between two rotation matrices, which for nearly equal rotations is
/// about the angle between them.
[[maybe_unused]] double matrix_difference(const Mat3& a, const Mat3& b) {
    double d = 0.0;
    for (int i = 0; i < 9; ++i) {
        d = std::max(d,
                     std::abs(a.m[static_cast<std::size_t>(i)] - b.m[static_cast<std::size_t>(i)]));
    }
    return d;
}

[[maybe_unused]] json reference() {
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/frames/reference.json");
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    return json::parse(s.str());
}

[[maybe_unused]] BodyOrientation::Settings constant_data(OrientationMode mode, double dut1,
                                                         double x, double y, double lod = 0.0) {
    BodyOrientation::Settings s;
    s.mode = mode;
    s.data.ut1_minus_utc = {dut1};
    s.data.lod = {lod};
    s.data.x = {x * arcsecond};
    s.data.y = {y * arcsecond};
    return s;
}

/// A satellite coasting over a rotating Earth with J2 gravity: no atmosphere, so that only the
/// frames differ between runs.
[[maybe_unused]] json coasting(const std::string& frame, const json& orientation) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth", "epoch": "2020-03-15T06:00:00Z" },
        "setup": {
            "models": { "gravity": { "type": "j2" } },
            "vehicle": { "mass": 100 },
            "initial_state": {
                "position": { "geodetic": { "latitude": 0.3, "longitude": 1.1, "altitude": 400000 } },
                "velocity": { "ned": [4000, 6550, 0] }
            },
            "integrator": { "method": "dopri5", "rtol": 1e-13, "atol": 1e-7 }
        }
    })json");
    c["run"]["integration_frame"] = frame;
    c["run"]["earth_orientation"] = orientation;
    return c;
}

} // namespace

TEST_CASE("dates are read with their time scale") {
    const auto d = parse_date("2027-06-01T12:00:00.25Z");
    REQUIRE(d);
    CHECK(d->scale == TimeScale::utc);
    CHECK(d->date.day + d->date.fraction ==
          doctest::Approx(2461558.0 + 0.25 / 86400.0).epsilon(1e-15));
    CHECK_FALSE(parse_date("2027-06-01T12:00:00"));
    CHECK_FALSE(parse_date("2027-06-01T12:00:00 XYZ"));
    CHECK_FALSE(parse_date("2027-06-01T12:00:00.Z"));
    CHECK_FALSE(parse_date("2027-06-01T24:00:00Z"));
    CHECK(format_date(d->date, TimeScale::utc, 3) == "2027-06-01T12:00:00.250Z");
#if FLUKT_WITH_ERFA
    CHECK(parse_date("2027-06-01 12:00:00 TT")->scale == TimeScale::tt);
    CHECK(parse_date("2027-06-01T12:00:00 TAI")->scale == TimeScale::tai);
    CHECK(parse_date("2027-06-01T12:00:00 TDB")->scale == TimeScale::tdb);
    CHECK(parse_date("2027-06-01T12:00:00 GPS")->scale == TimeScale::gps);
    // A second of 60 only where a leap second was inserted.
    CHECK(parse_date("2016-12-31T23:59:60.5Z"));
    CHECK_FALSE(parse_date("2017-12-31T23:59:60.5Z"));
    CHECK_THROWS_WITH((void)Epoch::parse("1950-01-01T00:00:00Z"),
                      doctest::Contains("UTC is defined from 1960"));
#else
    CHECK_FALSE(parse_date("2027-06-01T12:00:00 TT"));
#endif
}

#if FLUKT_WITH_ERFA

TEST_CASE("time scales match ERFA's own test values") {
    // From ERFA's test program t_erfa_c.c (release 2.0.1): eraUtctai, eraTaiutc, eraTaitt,
    // eraTttai, eraUtcut1, eraDat, eraDtf2d and eraD2dtf.
    const JulianDate utc{2453750.5, 0.892100694};
    const JulianDate tai = to_tai({utc, TimeScale::utc});
    CHECK(tai.day == 2453750.5);
    CHECK(std::abs(tai.fraction - 0.8924826384444444444) < 1e-12);
    const JulianDate back = from_tai({2453750.5, 0.892482639}, TimeScale::utc);
    CHECK(back.day == 2453750.5);
    CHECK(std::abs(back.fraction - 0.8921006945555555556) < 1e-12);
    const JulianDate tt = from_tai({2453750.5, 0.892482639}, TimeScale::tt);
    CHECK(tt.day == 2453750.5);
    CHECK(std::abs(tt.fraction - 0.892855139) < 1e-12);
    const JulianDate tai2 = to_tai({{2453750.5, 0.892482639}, TimeScale::tt});
    CHECK(tai2.day == 2453750.5);
    CHECK(std::abs(tai2.fraction - 0.892110139) < 1e-12);
    const JulianDate ut1 = from_tai(tai, TimeScale::ut1, 0.3341);
    CHECK(ut1.day == 2453750.5);
    CHECK(std::abs(ut1.fraction - 0.8921045608981481481) < 1e-12);
    CHECK(tai_minus_utc({2400000.5, 52791.0}) == 32.0); // 2003-06-01
    CHECK(tai_minus_utc({2400000.5, 54482.0}) == 33.0); // 2008-01-17
    CHECK(tai_minus_utc({2400000.5, 57997.0}) == 37.0); // 2017-09-01
    const auto leap = parse_date("1994-06-30T23:59:60.13599Z");
    REQUIRE(leap);
    CHECK(std::abs(leap->date.day + leap->date.fraction - 2449534.49999) < 1e-6);
    CHECK(format_date({2400000.5, 49533.99999}, TimeScale::utc, 5) == "1994-06-30T23:59:60.13599Z");
}

TEST_CASE("time scales match Astropy") {
    const json ref = reference();
    for (const json& c : ref.at("time_scales")) {
        CAPTURE(c.at("utc_text").get<std::string>());
        const Epoch e = Epoch::parse(c.at("utc_text").get<std::string>());
        const double dut1 = c.at("ut1_minus_utc").get<double>();
        // Two-part dates are compared by their difference, which keeps their precision.
        CHECK(std::abs(seconds_between(e.utc, jd(c.at("utc")))) < 1e-6);
        CHECK(std::abs(seconds_between(e.tai, jd(c.at("tai")))) < 1e-6);
        CHECK(std::abs(seconds_between(e.tt, jd(c.at("tt")))) < 1e-6);
        CHECK(std::abs(seconds_between(from_tai(e.tai, TimeScale::tdb), jd(c.at("tdb")))) < 1e-6);
        CHECK(std::abs(seconds_between(from_tai(e.tai, TimeScale::ut1, dut1), jd(c.at("ut1")))) <
              1e-6);
    }
    for (const json& c : ref.at("time_scales_reverse")) {
        CAPTURE(c.at("text").get<std::string>());
        const Epoch e = Epoch::parse(c.at("text").get<std::string>());
        CHECK(std::abs(seconds_between(e.utc, jd(c.at("utc")))) < 1e-6);
        CHECK(std::abs(seconds_between(e.tt, jd(c.at("tt")))) < 1e-6);
    }
    // GPS time runs 19 s behind TAI.
    const Epoch gps = Epoch::parse("2027-06-01T12:00:00 GPS");
    const Epoch tai = Epoch::parse("2027-06-01T12:00:19 TAI");
    CHECK(std::abs(seconds_between(gps.tai, tai.tai)) < 1e-9);
}

TEST_CASE("the celestial-to-terrestrial matrix matches ERFA") {
    // eraC2t06a in ERFA's test program: TT = UT1 = MJD 53736.0, with polar motion.
    {
        const Epoch e = Epoch::parse("2006-01-01T00:00:00 TT");
        // UT1 equal to TT: UT1 - UTC = TT - UTC = 32.184 s + TAI - UTC.
        const double dut1 = 32.184 + tai_minus_utc(e.utc);
        BodyOrientation::Settings s;
        s.mode = OrientationMode::frozen;
        s.data.ut1_minus_utc = {dut1};
        s.data.x = {2.55060238e-7};
        s.data.y = {1.860359247e-6};
        const BodyOrientation o(s, e, earth_rotation_rate);
        const Mat3 rc2t{
            -0.1810332128305897282,   0.9834769806938592296,    0.6555550962998436505e-4,
            -0.9834768134136214897,   -0.1810332203649130832,   0.5749800844905594110e-3,
            0.5773474024748545878e-3, 0.3961816829632690581e-4, 0.9999998325501747785};
        CHECK(matrix_difference(o.at_start().c_inertial_fixed, transpose(rc2t)) < 1e-12);
    }
    // With celestial pole offsets, against ERFA called from Python.
    const json ref = reference();
    for (const json& c : ref.at("erfa_c2t")) {
        const JulianDate tt = jd(c.at("tt"));
        const JulianDate ut1 = jd(c.at("ut1"));
        const Epoch e = Epoch::parse(format_date(tt, TimeScale::tt, 9));
        BodyOrientation::Settings s;
        s.mode = OrientationMode::frozen;
        s.data.ut1_minus_utc = {ut1.seconds_since(tt) + 32.184 + tai_minus_utc(e.utc)};
        s.data.x = {c.at("x").get<double>() * arcsecond};
        s.data.y = {c.at("y").get<double>() * arcsecond};
        s.data.dx = {c.at("dx").get<double>() * arcsecond};
        s.data.dy = {c.at("dy").get<double>() * arcsecond};
        const Mat3 rc2t =
            Mat3::from_rows(vec(c.at("rc2t")[0]), vec(c.at("rc2t")[1]), vec(c.at("rc2t")[2]));
        for (OrientationMode mode : {OrientationMode::frozen, OrientationMode::full}) {
            s.mode = mode;
            const BodyOrientation o(s, e, earth_rotation_rate);
            // Rounding: 1e-15 here, 3e-14 with the mathematics library of macOS.
            CHECK(matrix_difference(o.at(0.0, {}).c_inertial_fixed, transpose(rc2t)) < 1e-13);
        }
    }
}

TEST_CASE("Earth-fixed positions and velocities convert to the GCRS as in Astropy") {
    const json ref = reference();
    for (const json& c : ref.at("frames")) {
        CAPTURE(c.at("utc_text").get<std::string>());
        const Epoch e = Epoch::parse(c.at("utc_text").get<std::string>());
        for (OrientationMode mode : {OrientationMode::frozen, OrientationMode::full}) {
            const BodyOrientation o(constant_data(mode, c.at("ut1_minus_utc").get<double>(),
                                                  c.at("x").get<double>(), c.at("y").get<double>(),
                                                  c.at("lod").get<double>()),
                                    e, earth_rotation_rate);
            const FrameMotion m = o.at(0.0, {});
            for (const json& p : c.at("points")) {
                CAPTURE(p.at("name").get<std::string>());
                const Vec3 r = vec(p.at("itrs_position"));
                const Vec3 v = vec(p.at("itrs_velocity"));
                const Vec3 rg = m.c_inertial_fixed * r;
                CHECK(norm(rg - vec(p.at("gcrs_position"))) < 1e-6);
                // The frozen mode leaves out the slow turning of precession and nutation
                // (about 1e-11 rad/s), so only the full mode gets the velocity exactly. Astropy
                // differentiates numerically, which is accurate to about 3e-6 m/s here.
                const Vec3 vg = m.c_inertial_fixed * v + cross(m.omega, rg);
                const double tolerance = mode == OrientationMode::full ? 1e-5 : 1e-3;
                CHECK(norm(vg - vec(p.at("gcrs_velocity"))) < tolerance);
            }
        }
    }
}

TEST_CASE("a table of Earth orientation data gives the orientation between its rows") {
    const json c = reference().at("frames_table");
    BodyOrientation::Settings s;
    s.mode = OrientationMode::full;
    s.data.mjd = c.at("mjd").get<std::vector<double>>();
    s.data.ut1_minus_utc = c.at("ut1_minus_utc").get<std::vector<double>>();
    for (double x : c.at("x").get<std::vector<double>>()) {
        s.data.x.push_back(x * arcsecond);
    }
    for (double y : c.at("y").get<std::vector<double>>()) {
        s.data.y.push_back(y * arcsecond);
    }
    const BodyOrientation o(s, Epoch::parse(c.at("epoch_text").get<std::string>()),
                            earth_rotation_rate);
    const double t = c.at("seconds_after_epoch").get<double>();
    const Vec3 rg = o.at(t, {}).c_inertial_fixed * vec(c.at("itrs_position"));
    // Astropy interpolates the table linearly, Flukt smoothly; they differ by millimetres.
    const double difference = norm(rg - vec(c.at("gcrs_position")));
    MESSAGE("difference from Astropy between table rows: " << difference << " m");
    CHECK(difference < 0.02);

    // Wrong tables.
    BodyOrientation::Settings bad = s;
    bad.data.x.pop_back();
    CHECK_THROWS_WITH((void)BodyOrientation(bad, Epoch::parse("2020-03-15T00:00:00Z"), 7.3e-5),
                      doctest::Contains("\"x\" has 7 values but \"mjd\" has 8"));
    CHECK_THROWS_WITH((void)BodyOrientation(s, Epoch::parse("2021-03-15T00:00:00Z"), 7.3e-5),
                      doctest::Contains("but the epoch is MJD"));
}

TEST_CASE("the full orientation follows the exact one between its points") {
    const Epoch e = Epoch::parse("2027-06-01T12:00:00Z");
    BodyOrientation::Settings s = constant_data(OrientationMode::full, 0.05, 0.12, 0.38);
    s.data.dx = {0.0002 * arcsecond};
    const BodyOrientation full(s, e, earth_rotation_rate);
    std::vector<double> memory(static_cast<std::size_t>(full.memory_size()), 0.0);
    double worst = 0.0;
    for (int i = 0; i <= 200; ++i) {
        const double t = i * 3.0 * 86400.0 / 200.0 + 0.37 * i;
        const FrameMotion m = full.at(t, memory);
        // The exact orientation at t: ERFA's parts, and the same Earth rotation angle.
        Mat3 n, w;
        full.exact_parts(t, n, w);
        const Mat3 exact = n * transpose(frame_rotation_z(m.rotation_angle)) * w;
        worst = std::max(worst, matrix_difference(m.c_inertial_fixed, exact));
        // The memory only saves work.
        CHECK(matrix_difference(full.at(t, {}).c_inertial_fixed, m.c_inertial_fixed) == 0.0);
    }
    MESSAGE("largest difference from the exact orientation: " << worst << " rad");
    CHECK(worst < 1e-12); // 6 micrometres at the surface

    // The angular velocity and its rate are the derivatives of the orientation, here away from
    // the points where they are computed exactly.
    for (double t : {1000.0, 40000.0, 200000.0}) {
        const double dt = 20.0;
        const FrameMotion m = full.at(t, {});
        const Mat3 c1 = full.at(t + dt, {}).c_inertial_fixed;
        const Mat3 c0 = full.at(t - dt, {}).c_inertial_fixed;
        // The mean angular velocity over [t - dt, t + dt]; it changes too little to matter.
        const Vec3 omega = rotation_vector(c1 * transpose(c0)) / (2.0 * dt);
        CHECK(norm(omega - m.omega) < 5e-17); // 7e-13 of the spin
        const Vec3 w_rate =
            (full.at(t + dt, {}).omega - full.at(t - dt, {}).omega) / (2.0 * dt);
        CHECK(norm(w_rate - m.omega_rate) < 1e-19);
        // Precession and nutation turn the frame by about 1e-11 rad/s on top of the spin.
        CHECK(norm(m.omega) == doctest::Approx(earth_rotation_rate).epsilon(1e-6));
    }

    // The frozen orientation drifts by a fraction of an arcsecond a day.
    const BodyOrientation frozen(constant_data(OrientationMode::frozen, 0.05, 0.12, 0.38), e,
                                 earth_rotation_rate);
    const double day = 86400.0;
    const double drift = matrix_difference(frozen.at(day, {}).c_inertial_fixed,
                                           full.at(day, {}).c_inertial_fixed) /
                         arcsecond;
    MESSAGE("drift of the frozen orientation after a day: " << drift << " arcseconds");
    CHECK(drift < 0.5);
}

TEST_CASE("the IAU rotation models of other bodies match SPICE") {
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/frames/iau_reference.json");
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    const json ref = json::parse(s.str());
    double worst_matrix = 0.0, worst_omega = 0.0;
    for (const json& c : ref.at("cases")) {
        const std::string body = c.at("body").get<std::string>();
        CAPTURE(body);
        CAPTURE(c.at("tdb").get<std::string>());
        const BodyData* data = find_body(body);
        REQUIRE(data != nullptr);
        BodyOrientation::Settings settings;
        settings.mode = OrientationMode::full;
        const BodyOrientation o(settings, Epoch::parse(c.at("tdb").get<std::string>()), 0.0, data);
        const FrameMotion m = o.at(0.0, {});
        const json& r = c.at("j2000_to_fixed");
        const Mat3 to_fixed = Mat3::from_rows(vec(r[0]), vec(r[1]), vec(r[2]));
        const double difference = matrix_difference(m.c_inertial_fixed, transpose(to_fixed));
        worst_matrix = std::max(worst_matrix, difference);
        worst_omega = std::max(worst_omega, norm(m.omega - vec(c.at("omega_inertial"))));
        // The frozen mode starts from the same orientation.
        settings.mode = OrientationMode::frozen;
        const BodyOrientation frozen(settings, Epoch::parse(c.at("tdb").get<std::string>()), 0.0,
                                     data);
        CHECK(matrix_difference(frozen.at(0.0, {}).c_inertial_fixed, m.c_inertial_fixed) <
              1e-14);
    }
    MESSAGE("IAU rotation against SPICE: matrices within "
            << worst_matrix << ", angular velocities within " << worst_omega << " rad/s");
    // Mars and Jupiter turn fast: their prime meridian angle reaches millions of degrees, where
    // one unit in the last place is about 1e-11 rad. The slow rotators agree to about 1e-13.
    CHECK(worst_matrix < 5e-11);
    CHECK(worst_omega < 1e-12);
}

TEST_CASE("a run with an epoch starts in the GCRS and counts dates in every time scale") {
    json c = coasting("earth_inertial", "frozen");
    c["run"]["epoch"] = "2016-12-31T12:00:00Z";
    Simulation sim = Simulation::from_config(c);
    const Epoch e = Epoch::parse("2016-12-31T12:00:00Z");
    BodyOrientation::Settings settings;
    settings.mode = OrientationMode::frozen;
    const BodyOrientation o(settings, e, earth_rotation_rate);
    const Vec3 r_fixed = vec(json(sim.get_values("geo.position_fixed")));
    const Vec3 r = vec(json(sim.get_values("state.position")));
    CHECK(norm(r - o.at_start().c_inertial_fixed * r_fixed) < 1e-6);
    CHECK(norm(vec(json(sim.get_values("inertial.position"))) - r) == 0.0);
    // 2016-12-31 ends with a leap second, so its UTC day fraction counts 86401 seconds, as in
    // ERFA and Astropy.
    CHECK(sim.get("time.mjd_utc") == doctest::Approx(57753.0 + 43200.0 / 86401.0).epsilon(1e-14));
    CHECK(sim.get("time.mjd_tt") ==
          doctest::Approx(57753.5 + (36.0 + 32.184) / 86400.0).epsilon(1e-14));
    // A day later, across the leap second at the end of 2016: one second less of UTC.
    sim.advance_to(86400.0);
    CHECK(sim.get("time.mjd_utc") == doctest::Approx(57754.5 - 1.0 / 86400.0).epsilon(1e-13));
    CHECK(sim.get("time.mjd_tai") == doctest::Approx(57754.5 + 36.0 / 86400.0).epsilon(1e-13));
    // UT1 - UTC is zero at the epoch, and UT1 then runs with TAI.
    CHECK(sim.get("time.mjd_ut1") == doctest::Approx(57754.5).epsilon(1e-13));
    CHECK(sim.get("frame.rotation_angle") >= 0.0);
    CHECK(sim.get("frame.rotation_angle") < 2.0 * std::numbers::pi);
}

TEST_CASE("integrating in the inertial or the Earth-fixed frame gives the same flight") {
    // The Earth-fixed frame needs the full angular velocity of the Earth and, with the full
    // orientation, its rate of change; J2 must use the Earth's axis in the GCRS. A disagreement
    // in any of them would show here as metres after a few orbits.
    json data =
        json::parse(R"json({"ut1_minus_utc": -0.2, "x": 0.15, "y": 0.4, "dx": 0.0003})json");
    for (const std::string mode : {"simple", "frozen", "full"}) {
        CAPTURE(mode);
        json orientation = {{"mode", mode}, {"data", data}};
        Simulation inertial = Simulation::from_config(coasting("earth_inertial", orientation));
        Simulation fixed = Simulation::from_config(coasting("earth_fixed", orientation));
        const double end = 6.0 * 3600.0;
        inertial.advance_to(end);
        fixed.advance_to(end);
        const Vec3 a = vec(json(inertial.get_values("geo.position_fixed")));
        const Vec3 b = vec(json(fixed.get_values("geo.position_fixed")));
        const Vec3 ga = vec(json(inertial.get_values("inertial.position")));
        const Vec3 gb = vec(json(fixed.get_values("inertial.position")));
        const Vec3 va = vec(json(inertial.get_values("inertial.velocity")));
        const Vec3 vb = vec(json(fixed.get_values("inertial.velocity")));
        MESSAGE(mode << ": Earth-fixed positions differ by " << norm(a - b) << " m after 6 h");
        CHECK(norm(a - b) < 0.01);
        CHECK(norm(ga - gb) < 0.01);
        CHECK(norm(va - vb) < 1e-5);
        CHECK(inertial.get("orbit.inclination") ==
              doctest::Approx(fixed.get("orbit.inclination")).epsilon(1e-9));
        CHECK(inertial.get("geo.altitude") > 200000.0);
    }
}

TEST_CASE("Earth orientation settings are checked") {
    auto config = [](const char* run) {
        json c = coasting("earth_inertial", "frozen");
        c["run"] = merge_settings(c["run"], json::parse(run));
        return c;
    };
    CHECK_THROWS_WITH((void)Simulation::from_config(config(R"({"earth_orientation": "fozen"})")),
                      doctest::Contains("Did you mean 'frozen'"));
    json no_epoch = config(R"({"earth_orientation": "full"})");
    no_epoch["run"].erase("epoch");
    CHECK_THROWS_WITH((void)Simulation::from_config(no_epoch),
                      doctest::Contains("\"full\" orientation needs an epoch"));
    CHECK_THROWS_WITH((void)Simulation::from_config(
                          config(R"({"earth_orientation": {"mode": "full", "interval": 0}})")),
                      doctest::Contains("run.earth_orientation.interval"));
    CHECK_THROWS_WITH((void)Simulation::from_config(
                          config(R"({"earth_orientation": {"data": {"mjd": [1, 2], "x": 0.1}}})")),
                      doctest::Contains("with \"mjd\", expected a list"));
    CHECK_THROWS_WITH((void)Simulation::from_config(
                          config(R"({"earth_orientation": {"data": {"ut1_minus_utc": 37}}})")),
                      doctest::Contains("within 0.9 s"));
    CHECK_THROWS_WITH((void)Simulation::from_config(config(R"({"epoch": "2027-06-01T12:00:00"})")),
                      doctest::Contains("run.epoch"));
    json flat = json::parse(R"json({"format_version": 1,
        "run": {"central_body": "flat_earth", "earth_orientation": "simple"}})json");
    CHECK_THROWS_WITH((void)Simulation::from_config(flat),
                      doctest::Contains("a flat Earth does not turn"));
    json undated = coasting("earth_inertial", "simple");
    undated["run"].erase("epoch");
    undated["setup"]["record"] = json::parse(R"({"dates": {"variables": ["time.mjd_utc"]}})");
    CHECK_THROWS_WITH((void)Simulation::from_config(undated), doctest::Contains("need an epoch"));
}

#endif

TEST_CASE("the calendar date and the time of day are counted in UTC") {
    json c = coasting("earth_inertial", "simple");
    c["run"]["epoch"] = "2016-12-31T23:59:00Z";
    Simulation sim = Simulation::from_config(c);
    CHECK(sim.get("time.year") == 2016.0);
    CHECK(sim.get("time.month") == 12.0);
    CHECK(sim.get("time.day") == 31.0);
    CHECK(sim.get("time.seconds_of_day") == doctest::Approx(86340.0).epsilon(1e-12));
    if (has_time_scales()) {
        // The day ends with a leap second, so it has 86401 seconds.
        CHECK(sim.get("time.day_of_year") ==
              doctest::Approx(366.0 + 86340.0 / 86401.0).epsilon(1e-14));
        sim.advance_to(60.5);
        CHECK(sim.get("time.day") == 31.0);
        CHECK(sim.get("time.seconds_of_day") == doctest::Approx(86400.5).epsilon(1e-12));
        sim.advance_to(61.25);
    } else {
        // Without ERFA there are no leap seconds.
        CHECK(sim.get("time.day_of_year") == doctest::Approx(366.0 + 86340.0 / 86400.0));
        sim.advance_to(60.25);
    }
    CHECK(sim.get("time.year") == 2017.0);
    CHECK(sim.get("time.month") == 1.0);
    CHECK(sim.get("time.day") == 1.0);
    CHECK(sim.get("time.day_of_year") == doctest::Approx(1.0 + 0.25 / 86400.0).epsilon(1e-14));
    CHECK(sim.get("time.seconds_of_day") == doctest::Approx(0.25).epsilon(1e-9));
    // Without an epoch there is no date.
    json none = coasting("earth_inertial", "simple");
    none["run"].erase("epoch");
    Simulation undated = Simulation::from_config(none);
    CHECK_THROWS_WITH((void)undated.get("time.day"), doctest::Contains("need an epoch"));
}

TEST_CASE("a force that depends on the time of day stops the integrator at midnight") {
    json c = coasting("earth_inertial", "simple");
    c["run"]["epoch"] = "2027-06-01T23:58:00Z";
    c["setup"]["models"]["push"] = {{"type", "force"},
                                    {"frame", "integration"},
                                    {"components", {"1e-3 * time.seconds_of_day", 0, 0}}};
    Simulation sim = Simulation::from_config(c);
    bool stopped = false;
    while (sim.time() < 300.0 && sim.status().running()) {
        sim.step();
        stopped = stopped || std::abs(sim.time() - 120.0) < 1e-6;
    }
    CHECK(stopped);
}

TEST_CASE("a flight that starts on the ground does not start below it") {
    // Converting the starting position to the integration frame and back rounds; the start is
    // moved up by a few nanometres where needed, so that geo.altitude < 0 is false at first.
    std::vector<std::string> modes{"simple"};
    if (has_time_scales()) {
        modes = {"simple", "frozen", "full"};
    }
    for (const std::string& mode : modes) {
        for (const char* frame : {"earth_inertial", "earth_fixed"}) {
            for (int site = 0; site < 40; ++site) {
                json c = json::parse(R"json({"format_version": 1,
                    "run": {"central_body": "earth", "epoch": "2027-06-01T12:00:00Z"},
                    "setup": {"models": {"gravity": {"type": "j2"}}, "vehicle": {"mass": 1},
                              "stop": "geo.altitude < 0"}})json");
                c["run"]["earth_orientation"] = mode;
                c["run"]["integration_frame"] = frame;
                const double h = site % 3 == 0 ? 0.0 : 100.0 * site;
                c["setup"]["initial_state"]["position"]["geodetic"] = {
                    {"latitude", -1.5 + 0.077 * site},
                    {"longitude", -3.1 + 0.157 * site},
                    {"altitude", h}};
                Simulation sim = Simulation::from_config(c);
                sim.advance_to(0.0);
                CAPTURE(mode);
                CAPTURE(site);
                CHECK(sim.get("geo.altitude") >= h);
                CHECK(sim.get("geo.altitude") < h + 1e-7);
                CHECK(sim.status().running());
            }
        }
    }
}
