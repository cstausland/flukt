// Milestone 10: orbits, central bodies, the higher-order integrator and orbital models.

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

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// A body coasting around a central body under point-mass gravity, from a Cartesian state in
/// the integration frame.
json coaster(const char* body, double radius, double speed) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "epoch": "2027-06-01T12:00:00Z" },
        "setup": {
            "models": { "gravity": { "type": "point_mass" } },
            "vehicle": { "mass": 100 },
            "integrator": { "method": "dop853", "rtol": 1e-13, "atol": 1e-9 }
        }
    })json");
    c["run"]["central_body"] = body;
    c["setup"]["initial_state"]["position"]["cartesian"] = {radius, 0.0, 0.0};
    c["setup"]["initial_state"]["velocity"]["cartesian"] = {0.0, speed * 0.6, speed * 0.8};
    return c;
}

} // namespace

TEST_CASE("an orbit around the Moon keeps Kepler's period in either integration frame") {
    const BodyData* moon = find_body("moon");
    REQUIRE(moon != nullptr);
    const double r = 1.9e6;
    const double v = std::sqrt(moon->gm / r);
    const double period = 2.0 * std::numbers::pi * std::sqrt(r * r * r / moon->gm);
    for (const std::string mode : {"simple", "full"}) {
        CAPTURE(mode);
        json c = coaster("moon", r, v);
        c["run"]["orientation"] = mode;
        Simulation inertial = Simulation::from_config(c);
        inertial.advance_to(period);
        // Back where it started after one period of a circular two-body orbit.
        const Vec3 end = vec(inertial.get_values("inertial.position"));
        CHECK(norm(end - Vec3{r, 0.0, 0.0}) < 1e-3);
        CHECK(inertial.get("orbit.eccentricity") < 1e-9);
        // The same flight integrated in the Moon-fixed frame, with the Moon's IAU rotation.
        json fixed_config = c;
        fixed_config["run"]["integration_frame"] = "moon_fixed";
        Simulation start = Simulation::from_config(c);
        fixed_config["setup"]["initial_state"]["position"]["cartesian"] =
            json(start.get_values("geo.position_fixed"));
        fixed_config["setup"]["initial_state"]["velocity"]["cartesian"] =
            json(start.get_values("geo.velocity_fixed"));
        Simulation fixed = Simulation::from_config(fixed_config);
        fixed.advance_to(period);
        const double difference = norm(vec(fixed.get_values("inertial.position")) - end);
        MESSAGE(mode << ": Moon-fixed and inertial integrations differ by " << difference
                     << " m after an orbit");
        CHECK(difference < 1e-3);
    }
}

TEST_CASE("a central body's constants can be changed") {
    // A spherical, non-rotating Earth, as in NASA's atmospheric check case 4.
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": { "name": "earth", "flattening": 0, "equatorial_radius": 6371007.1809,
                                   "rotation_rate": 0, "mu": 3.986004418e14 } },
        "setup": {
            "models": { "gravity": { "type": "point_mass" } },
            "vehicle": { "mass": 1 },
            "initial_state": { "position": { "geodetic": { "latitude": 0.6, "longitude": 0.1,
                                                          "altitude": 9144 } } }
        }
    })json");
    Simulation sim = Simulation::from_config(c);
    const double r = norm(vec(sim.get_values("state.position")));
    CHECK(r == doctest::Approx(6371007.1809 + 9144).epsilon(1e-14));
    sim.advance_to(10.0);
    // Free fall with no rotation: straight down.
    CHECK(sim.get("geo.latitude") == doctest::Approx(0.6).epsilon(1e-12));
    CHECK(norm(vec(sim.get_values("frame.angular_velocity"))) == 0.0);

    auto fails = [](const char* text, const char* message) {
        json config = json::parse(R"({"format_version": 1, "run": {},
            "setup": {"vehicle": {"mass": 1}, "initial_state": {"position": {"geodetic":
            {"latitude": 0, "longitude": 0}}}}})");
        config["run"] = json::parse(text);
        CHECK_THROWS_WITH((void)Simulation::from_config(config), doctest::Contains(message));
    };
    fails(R"({"central_body": "mrs"})", "Did you mean 'mars'");
    fails(R"({"central_body": {"mu": 1}})", "needs a \"name\"");
    fails(R"({"central_body": {"name": "earth", "polar_radius": 7e6}})",
          "must not exceed the equatorial radius");
    fails(R"({"central_body": "moon", "integration_frame": "earth_inertial"})",
          "expected \"moon_inertial\" or \"moon_fixed\"");
    fails(R"({"central_body": "moon", "earth_orientation": "simple"})", "use \"orientation\"");
    fails(
        R"({"central_body": {"name": "earth", "rotation_rate": 0}, "epoch": "2027-06-01T12:00:00Z",
              "earth_orientation": "frozen"})",
        "needs the \"simple\" orientation");
    json moon_air = coaster("moon", 1.8e6, 1600.0);
    moon_air["setup"]["models"]["atmosphere"] = {{"type", "us1976"}};
    CHECK_THROWS_WITH((void)Simulation::from_config(moon_air),
                      doctest::Contains("describes the Earth's air"));
    json moon_j2 = coaster("moon", 1.8e6, 1600.0);
    moon_j2["setup"]["models"]["gravity"] = {{"type", "j2"}};
    CHECK_THROWS_WITH((void)Simulation::from_config(moon_j2), doctest::Contains("j2"));
    moon_j2["setup"]["models"]["gravity"]["j2"] = 2.03e-4;
    CHECK_NOTHROW((void)Simulation::from_config(moon_j2));
}

TEST_CASE("states can have tolerances of their own") {
    // An orbit with positions held to a millimetre per step, whatever their size.
    json c = coaster("earth", 7.0e6, std::sqrt(earth_mu / 7.0e6));
    c["setup"]["models"]["gravity"]["mu"] = earth_mu;
    c["setup"]["integrator"] = json::parse(R"({"method": "dop853", "rtol": 1e-6, "atol": 1e-6,
        "tolerances": {"state.position": {"rtol": 0, "atol": 1e-3},
                       "state.velocity": {"rtol": 0, "atol": 1e-6}}})");
    Simulation tight = Simulation::from_config(c);
    tight.advance_to(6000.0);
    c["setup"]["integrator"].erase("tolerances");
    Simulation loose = Simulation::from_config(c);
    loose.advance_to(6000.0);
    CHECK(tight.statistics().steps > loose.statistics().steps);
    const double r = 7.0e6;
    const double n = std::sqrt(earth_mu / (r * r * r));
    // The exact circular orbit, in the plane of the initial position and velocity.
    const Vec3 exact =
        Vec3{std::cos(n * 6000.0), 0.6 * std::sin(n * 6000.0), 0.8 * std::sin(n * 6000.0)} * r;
    const double tight_error = norm(vec(tight.get_values("state.position")) - exact);
    const double loose_error = norm(vec(loose.get_values("state.position")) - exact);
    MESSAGE("position error after 6000 s: " << tight_error << " m with tolerances per state, "
                                            << loose_error << " m without");
    CHECK(tight_error < 0.01);
    CHECK(tight_error < loose_error);

    c["setup"]["integrator"]["tolerances"] = json::parse(R"({"state.positon": {"atol": 1}})");
    CHECK_THROWS_WITH((void)Simulation::from_config(c),
                      doctest::Contains("Did you mean 'state.position'"));
    c["setup"]["integrator"]["tolerances"] =
        json::parse(R"({"state.position": {"atol": 0, "rtol": 0}})");
    CHECK_THROWS_WITH((void)Simulation::from_config(c), doctest::Contains("not both zero"));
}

#if FLUKT_WITH_ERFA
TEST_CASE("ERFA's ephemerides agree with JPL's DE440 within their stated accuracy") {
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/frames/ephemeris_reference.json");
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    const json ref = json::parse(s.str());
    for (const json& c : ref.at("cases")) {
        const std::string body = c.at("body").get<std::string>();
        const std::string center = c.at("center").get<std::string>();
        CAPTURE(body);
        CAPTURE(center);
        CAPTURE(c.at("tdb").get<std::string>());
        const Epoch e = Epoch::parse(c.at("tdb").get<std::string>());
        const BodyState st = ephemeris_state(*find_body(body), *find_body(center), e.tt);
        const auto& p = c.at("position");
        const Vec3 jpl{p[0].get<double>(), p[1].get<double>(), p[2].get<double>()};
        const double error = norm(st.position - jpl);
        // ERFA's stated accuracy: the Earth a few km, the Moon 32 km at worst; the planets up to
        // 7 (Venus), 26 (Mars) and 78 (Jupiter) arcseconds in direction, which is some 4000,
        // 30000 and 300000 km at their distances from the Sun.
        const double allowed = body == "moon" || center == "moon" ? 35e3
                               : body == "sun"                    ? 10e3
                               : body == "venus"                  ? 5e6
                               : body == "mars"                   ? 3e7
                                                                  : 3.5e8;
        CHECK(error < allowed);
        MESSAGE(body << " from " << center << ": " << error / 1000.0 << " km from DE440");
    }
}
#endif

TEST_CASE("spherical-harmonic gravity matches an independent computation") {
    std::ifstream in(std::string(FLUKT_TEST_DATA_DIR) + "/nesc_orbital/harmonics_reference.json");
    REQUIRE(in.good());
    std::stringstream s;
    s << in.rdbuf();
    const json ref = json::parse(s.str());
    double worst = 0.0;
    for (const json& c : ref.at("cases")) {
        json config = json::parse(R"json({"format_version": 1,
            "run": {"central_body": "earth", "integration_frame": "earth_fixed"},
            "setup": {"vehicle": {"mass": 1}, "models": {"gravity": {"type": "harmonics"}}}})json");
        json& g = config["setup"]["models"]["gravity"];
        g["coefficients"] = std::string(FLUKT_TEST_DATA_DIR) + "/nesc_orbital/gem_t1_8x8.gfc";
        g["degree"] = c.at("degree");
        g["order"] = c.at("order");
        config["setup"]["initial_state"]["position"]["cartesian"] = c.at("position_fixed");
        Simulation sim = Simulation::from_config(config);
        const Vec3 a = vec(sim.get_values("gravity.acceleration"));
        const auto& e = c.at("acceleration_fixed");
        const Vec3 expected{e[0].get<double>(), e[1].get<double>(), e[2].get<double>()};
        worst = std::max(worst, norm(a - expected) / norm(expected));
    }
    MESSAGE("harmonics against an independent 40-digit computation: " << worst << " relative");
    CHECK(worst < 1e-13);

    // A field with only J2 is the J2 model.
    json config = json::parse(R"json({"format_version": 1,
        "run": {"central_body": "earth", "integration_frame": "earth_inertial"},
        "setup": {"vehicle": {"mass": 1},
                  "initial_state": {"position": {"cartesian": [5e6, 3e6, 3.5e6]}}}})json");
    config["setup"]["models"]["gravity"] = {
        {"type", "harmonics"},
        {"coefficients", json::array({json::array({2, 0, -earth_j2 / std::sqrt(5.0), 0.0})})}};
    const Vec3 h = vec(Simulation::from_config(config).get_values("gravity.acceleration"));
    config["setup"]["models"]["gravity"] = {{"type", "j2"}};
    const Vec3 j = vec(Simulation::from_config(config).get_values("gravity.acceleration"));
    CHECK(norm(h - j) / norm(j) < 1e-15);

    // Errors.
    config["setup"]["models"]["gravity"] = {{"type", "harmonics"},
                                            {"coefficients", "no_such_file.gfc"}};
    CHECK_THROWS_WITH((void)Simulation::from_config(config), doctest::Contains("no_such_file.gfc"));
    config["setup"]["models"]["gravity"] = {
        {"type", "harmonics"},
        {"coefficients", std::string(FLUKT_TEST_DATA_DIR) + "/nesc_orbital/gem_t1_8x8.gfc"},
        {"degree", 9}};
    CHECK_THROWS_WITH((void)Simulation::from_config(config), doctest::Contains("up to degree 8"));
    config["setup"]["models"]["gravity"]["degree"] = 4;
    config["setup"]["models"]["gravity"]["order"] = 5;
    CHECK_THROWS_WITH((void)Simulation::from_config(config),
                      doctest::Contains("cannot exceed the degree"));
}

#if FLUKT_WITH_ERFA
TEST_CASE("radiation pressure through the Earth's shadow does not depend on the step") {
    // A low orbit that passes through the shadow twice in three hours. The force drops to zero
    // through the penumbra in a few seconds, with kinks at its edges; the integrator stops at
    // them, so that its steps never straddle one.
    json c = coaster("earth", 6878137.0, 1.001 * std::sqrt(earth_mu / 6878137.0));
    c["run"]["epoch"] = "2024-09-01T18:30:00Z";
    c["setup"]["models"]["gravity"]["mu"] = earth_mu;
    c["setup"]["models"]["light"] = {{"type", "radiation_pressure"}, {"area", 20}, {"cr", 1.5}};
    for (const std::string shadow : {"conical", "cylindrical"}) {
        CAPTURE(shadow);
        c["setup"]["models"]["light"]["shadow"] = shadow;
        double lowest = 1.0, highest = 0.0, between = 0.0;
        Simulation sampled = Simulation::from_config(c);
        for (int t = 0; t <= 10800; t += 2) {
            sampled.advance_to(t);
            const double nu = sampled.get("light.illumination");
            lowest = std::min(lowest, nu);
            highest = std::max(highest, nu);
            if (nu > 0.0 && nu < 1.0) {
                between = nu;
            }
            // The force: the pressure of sunlight at 1 au on 20 m^2 (the distance from the Sun
            // is within 1.7 % of 1 au at this time of year), times the visible part of the Sun.
            const double f = norm(vec(sampled.get_values("light.force")));
            CHECK(f == doctest::Approx(1.5 * 20 * 4.56e-6 * nu).epsilon(0.04));
        }
        CHECK(lowest == 0.0);
        CHECK(highest == 1.0);
        if (shadow == "conical") {
            CHECK(between > 0.0); // a penumbra
        } else {
            CHECK(between == 0.0); // none
        }
        std::vector<Vec3> ends;
        for (double max_step : {600.0, 20.0}) {
            c["setup"]["integrator"]["max_step"] = max_step;
            Simulation sim = Simulation::from_config(c);
            sim.advance_to(10800.0);
            ends.push_back(vec(sim.get_values("state.position")));
        }
        c["setup"]["integrator"].erase("max_step");
        const double difference = norm(ends[0] - ends[1]);
        MESSAGE(shadow << ": steps of at most 600 s and 20 s end " << difference << " m apart");
        CHECK(difference < 2e-5);
    }
}
#endif
