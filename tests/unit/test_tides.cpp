// Milestone 17: tides of the Earth's gravity field. Orekit checks them to 0.3 mm over a day
// (tests/validation/test_orekit.cpp); these tests check their physics and settings.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <string>
#include <vector>

using namespace flukt;

#if FLUKT_WITH_ERFA

namespace {

const std::string fes = std::string(FLUKT_TEST_DATA_DIR) + "/orekit/fes2004_20x20.dat";

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// A satellite at 500 km with the given tide models, with Earth orientation data (polar
/// motion) when `polar_motion`.
json tidal_flight(const json& models, bool polar_motion = true) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "epoch": "2024-09-01T18:30:00Z", "integration_frame": "earth_inertial" },
        "setup": {
            "models": { "gravity": { "type": "point_mass" } },
            "vehicle": { "mass": 100 },
            "initial_state": {
                "position": { "cartesian": [6878137, 0, 0], "frame": "inertial" },
                "velocity": { "cartesian": [0, 4732, 5970], "frame": "inertial" }
            },
            "integrator": { "method": "dop853", "rtol": 1e-12, "atol": 1e-6 }
        }
    })json");
    c["run"]["earth_orientation"] = {{"mode", "full"}};
    if (polar_motion) {
        c["run"]["earth_orientation"]["data"] = {{"x", 0.21 * std::numbers::pi / 648000.0},
                                                 {"y", 0.45 * std::numbers::pi / 648000.0}};
    }
    for (const auto& [name, m] : models.items()) {
        c["setup"]["models"][name] = m;
    }
    return c;
}

} // namespace

TEST_CASE("the solid Earth tides pull as the degree-2 tide of an elastic Earth, to within the "
          "spread of the Love numbers") {
    Simulation sim = Simulation::from_config(tidal_flight(
        {{"tides",
          {{"type", "solid_tides"}, {"tide_system", "tide_free"}, {"pole_tide", false}}}}));
    const Vec3 a = vec(sim.get_values("tides.acceleration"));
    // Montenbruck and Gill, Satellite Orbits, eq. (3.80), with one Love number k2 for all
    // orders: a = k2 GM_b R^5 / (2 r_b^3 r^4) [(3 - 15 c^2) e + 6 c e_b], c = e . e_b.
    const Vec3 r = vec(sim.get_values("inertial.position"));
    const Epoch epoch = Epoch::parse("2024-09-01T18:30:00Z");
    const BodyData& earth = *find_body("earth");
    Vec3 expected;
    for (const char* name : {"sun", "moon"}) {
        const BodyData& b = *find_body(name);
        const EphemerisTrack track(analytic_ephemeris(), b, earth, epoch);
        const Vec3 rb = track.position(0.0, {});
        const Vec3 e = r * (1.0 / norm(r)), eb = rb * (1.0 / norm(rb));
        const double c = dot(e, eb);
        const double radius = wgs84.a;
        const double k2 = 0.30;
        expected = expected + (e * (3.0 - 15.0 * c * c) + eb * (6.0 * c)) *
                                  (k2 * b.gm * std::pow(radius, 5) /
                                   (2.0 * std::pow(norm(rb), 3) * std::pow(norm(r), 4)));
    }
    MESSAGE("solid tides " << norm(a) << " m/s^2, the elastic degree-2 formula " << norm(expected)
                           << ", apart by " << norm(a - expected) / norm(expected));
    CHECK(norm(a) > 1e-8);
    CHECK(norm(a - expected) < 0.03 * norm(expected));
}

TEST_CASE("a zero-tide field leaves the permanent tide out of the solid Earth tides") {
    json tide_free = {{"type", "solid_tides"}, {"tide_system", "tide_free"}, {"pole_tide", false}};
    json zero_tide = tide_free;
    zero_tide["tide_system"] = "zero_tide";
    Simulation a = Simulation::from_config(tidal_flight({{"tides", tide_free}}));
    Simulation b = Simulation::from_config(tidal_flight({{"tides", zero_tide}}));
    // The difference is the acceleration of dC20 = -A0 H0 k20 alone, a J2-like pull.
    const Vec3 d =
        vec(b.get_values("tides.acceleration")) - vec(a.get_values("tides.acceleration"));
    const double c20 = -4.4228e-8 * -0.31460 * 0.30190;
    const Vec3 r = vec(a.get_values("inertial.position"));
    // On the equator (z = 0) a C20 field pulls radially: -3 sqrt(5)/2 C20 mu R^2 / r^4 outward.
    const double expected =
        -1.5 * std::sqrt(5.0) * c20 * earth_mu * wgs84.a * wgs84.a / std::pow(norm(r), 4);
    CHECK(dot(d, r * (1.0 / norm(r))) == doctest::Approx(-expected).epsilon(0.01));
}

TEST_CASE("the pole tides need polar motion") {
    json models = {{"solid", {{"type", "solid_tides"}, {"tide_system", "tide_free"}}},
                   {"ocean", {{"type", "ocean_tides"}, {"coefficients", fes}, {"degree", 8}}}};
    json no_pole = models;
    no_pole["solid"]["pole_tide"] = false;
    no_pole["ocean"]["pole_tide"] = false;
    // Without data on polar motion they are left out.
    Simulation without_data = Simulation::from_config(tidal_flight(models, false));
    Simulation without_both = Simulation::from_config(tidal_flight(no_pole, false));
    CHECK(norm(vec(without_data.get_values("solid.acceleration")) -
               vec(without_both.get_values("solid.acceleration"))) == 0.0);
    // With it, they change the acceleration slightly.
    Simulation with_data = Simulation::from_config(tidal_flight(models));
    Simulation with_none = Simulation::from_config(tidal_flight(no_pole));
    const double solid = norm(vec(with_data.get_values("solid.acceleration")) -
                              vec(with_none.get_values("solid.acceleration")));
    const double ocean = norm(vec(with_data.get_values("ocean.acceleration")) -
                              vec(with_none.get_values("ocean.acceleration")));
    // About 1e-8 m/s^2 for a pole 0.1 arcseconds from the secular pole (dC21 ~ 1.5e-10).
    CHECK(solid > 1e-9);
    CHECK(solid < 1e-7);
    CHECK(ocean > 1e-13);
    CHECK(ocean < solid);
}

TEST_CASE("the ocean tides between exact points match the exact tides") {
    json exact = {{"type", "ocean_tides"}, {"coefficients", fes}, {"degree", 20}, {"interval", 0}};
    json between = exact;
    between["interval"] = 600;
    Simulation a = Simulation::from_config(tidal_flight({{"tides", exact}}));
    Simulation b = Simulation::from_config(tidal_flight({{"tides", between}}));
    double worst = 0.0;
    for (const double t : {137.0, 450.0, 1234.5, 3000.0, 5432.1}) {
        a.advance_to(t);
        b.advance_to(t);
        const Vec3 x = vec(a.get_values("tides.acceleration"));
        const Vec3 y = vec(b.get_values("tides.acceleration"));
        worst = std::max(worst, norm(x - y) / norm(x));
    }
    MESSAGE("interpolated ocean tides differ from the exact ones by " << worst << " at most");
    CHECK(worst < 1e-5);
    CHECK(norm(vec(a.get_values("state.position")) - vec(b.get_values("state.position"))) < 1e-4);
}

TEST_CASE("secondary waves add to the main waves of FES2004") {
    json main = {{"type", "ocean_tides"},
                 {"coefficients", fes},
                 {"degree", 20},
                 {"secondary_waves", false},
                 {"pole_tide", false}};
    json all = main;
    all["secondary_waves"] = true;
    Simulation a = Simulation::from_config(tidal_flight({{"tides", main}}));
    Simulation b = Simulation::from_config(tidal_flight({{"tides", all}}));
    const Vec3 x = vec(a.get_values("tides.acceleration"));
    const Vec3 y = vec(b.get_values("tides.acceleration"));
    // The secondary waves are about a fifth of the tides (IERS: the main waves give 80 %).
    CHECK(norm(x - y) > 0.01 * norm(x));
    CHECK(norm(x - y) < 0.5 * norm(x));
}

TEST_CASE("mistakes with tides give clear messages") {
    json c = tidal_flight({{"tides", {{"type", "solid_tides"}}}});
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("tide_system"), ConfigError);
    c = tidal_flight({{"tides", {{"type", "ocean_tides"}, {"coefficients", "no_such_file.dat"}}}});
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("flukt download fes2004"),
                         ConfigError);
    c = tidal_flight({{"tides", {{"type", "ocean_tides"}, {"coefficients", fes}, {"degree", 30}}}});
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("up to degree 20"),
                         ConfigError);
    c = tidal_flight({{"tides", {{"type", "solid_tides"}, {"tide_system", "tide_free"}}}});
    c["run"].erase("epoch");
    c["run"]["earth_orientation"] = "simple";
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("set run.epoch"),
                         ConfigError);
    c = tidal_flight({{"tides", {{"type", "solid_tides"}, {"tide_system", "tide_free"}}}});
    c["run"]["central_body"] = "moon";
    c["run"].erase("earth_orientation");
    c["run"].erase("integration_frame");
    CHECK_THROWS_WITH_AS((void)Simulation::from_config(c), doctest::Contains("those of the Earth"),
                         ConfigError);
}

#endif
