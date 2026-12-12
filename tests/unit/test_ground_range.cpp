// The distances from the launch point along the ground: launch.ground_range, launch.downrange
// and launch.crossrange, the launch point and azimuth they are measured from, and the
// geodesics they come from (GeographicLib, third_party/geographiclib).

#include <flukt/flukt.hpp>
#include <flukt/frames/geodesic.hpp>
#include <flukt/math/quat.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>

using namespace flukt;

namespace {

constexpr double pi = std::numbers::pi;
constexpr double deg = pi / 180.0;

std::string setup_error(const json& config) {
    try {
        (void)build_model(config);
    } catch (const ConfigError& e) {
        return e.what();
    }
    return "no error";
}

bool has(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

} // namespace

TEST_CASE("geodesics agree with GeographicLib's own test values") {
    const Geodesic g{Ellipsoid{}}; // WGS84
    // From GeographicLib C 2.2's tests/geodtest.c: lat1, lon1, azi1, lat2, lon2, azi2 (degrees)
    // and the distance s12 (metres), from Karney's test set of geodesics on WGS84.
    const double cases[][7] = {{35.60777, -139.44815, 111.098748429560326, -11.17491, -69.95921,
                                129.289270889708762, 8935244.5604818305},
                               {55.52454, 106.05087, 22.020059880982801, 77.03196, 197.18234,
                                109.112041110671519, 4105086.1713924406},
                               {-21.97856, 142.59065, -32.44456876433189, 41.84138, 98.56635,
                                -41.84359951440466, 8394328.894657671}};
    for (const auto& c : cases) {
        const Geodesic::Inverse i = g.inverse(c[0] * deg, c[1] * deg, c[3] * deg, c[4] * deg);
        CHECK(i.distance == doctest::Approx(c[6]).epsilon(1e-14));
        CHECK(i.azimuth1 == doctest::Approx(c[2] * deg).epsilon(1e-13));
        CHECK(i.azimuth2 == doctest::Approx(c[5] * deg).epsilon(1e-13));
        const Geodesic::Direct d = g.direct(c[0] * deg, c[1] * deg, c[2] * deg, c[6]);
        CHECK(d.latitude == doctest::Approx(c[3] * deg).epsilon(1e-13));
        CHECK(std::remainder(d.longitude - c[4] * deg, 2 * pi) ==
              doctest::Approx(0.0).epsilon(1e-13));
        CHECK(d.azimuth == doctest::Approx(c[5] * deg).epsilon(1e-13));
    }
    // geodtest.c's GeodSolve0, New York (JFK) to Paris (CDG), and GeodSolve9, two points
    // nearly opposite each other, where Vincenty's method fails.
    CHECK(std::abs(g.inverse(40.6 * deg, -73.8 * deg, 49.01666667 * deg, 2.55 * deg).distance -
                   5853226) < 0.5);
    CHECK(std::abs(g.inverse(56.320923501171 * deg, 0.0, -56.320923501171 * deg,
                             179.664747671772880215 * deg)
                       .distance -
                   19993558.287) < 0.5e-3);
}

TEST_CASE("a point's distance along and across a geodesic") {
    const Geodesic g{Ellipsoid{}};
    const double lat0 = 1.07, lon0 = 0.27, az0 = 0.6;
    // The start itself.
    Geodesic::AlongAcross a = g.along_across(lat0, lon0, az0, lat0, lon0);
    CHECK(a.along == 0.0);
    CHECK(a.across == 0.0);
    // Points on the line, ahead and behind.
    for (const double s : {1e3, 4e5, 3e6, -2e5}) {
        const Geodesic::Direct p = g.direct(lat0, lon0, az0, s);
        a = g.along_across(lat0, lon0, az0, p.latitude, p.longitude);
        CHECK(a.along == doctest::Approx(s).epsilon(1e-12));
        CHECK(std::abs(a.across) < 1e-6);
    }
    // Points off the line: from a point of it, at a right angle to it, to the right (positive)
    // and to the left (negative).
    for (const double s : {4e5, 5e6, -3e5}) {
        for (const double c : {5e4, -5e4, 1e6}) {
            const Geodesic::Direct foot = g.direct(lat0, lon0, az0, s);
            const Geodesic::Direct p =
                g.direct(foot.latitude, foot.longitude, foot.azimuth + (c > 0 ? pi / 2 : -pi / 2),
                         std::abs(c));
            a = g.along_across(lat0, lon0, az0, p.latitude, p.longitude);
            CHECK(std::abs(a.along - s) < 1e-6);
            CHECK(std::abs(a.across - c) < 1e-6);
        }
    }
    // On a sphere, the right-angled spherical triangle gives both in closed form.
    const double r = 6371000.0;
    const Geodesic sphere{Ellipsoid{r, 0.0}};
    const double lat = 0.4, lon = 1.9;
    const Geodesic::Inverse i = sphere.inverse(lat0, lon0, lat, lon);
    const double sigma = i.distance / r;
    const double angle = i.azimuth1 - az0;
    a = sphere.along_across(lat0, lon0, az0, lat, lon);
    CHECK(a.along ==
          doctest::Approx(r * std::atan2(std::sin(sigma) * std::cos(angle), std::cos(sigma)))
              .epsilon(1e-12));
    CHECK(a.across ==
          doctest::Approx(r * std::asin(std::sin(sigma) * std::sin(angle))).epsilon(1e-12));
}

TEST_CASE("over a flat Earth, the ranges are distances in the horizontal plane") {
    // A shot in vacuum at azimuth 0.3 lands 100^2 sin(1.4) / g from where it started.
    json c = json::parse(R"({"format_version": 1, "run": {"central_body": "flat_earth"},
      "setup": {"initial_state": {"velocity": {"launch": {"speed": 100, "azimuth": 0.3, "elevation": 0.7}}},
                "models": {"gravity": {"type": "constant"}},
                "stop": "geo.altitude < 0"}})");
    const double range = 100.0 * 100.0 * std::sin(1.4) / 9.80665;
    {
        Simulation sim(build_model(c));
        CHECK(sim.get("launch.azimuth") == 0.3);
        REQUIRE(sim.run().finished());
        CHECK(sim.get("launch.ground_range") == doctest::Approx(range).epsilon(1e-9));
        CHECK(sim.get("launch.downrange") == doctest::Approx(range).epsilon(1e-9));
        CHECK(std::abs(sim.get("launch.crossrange")) < 1e-9);
    }
    // Measured along a line turned 90 degrees clockwise, the shot went to its left.
    c["setup"]["initial_state"]["launch"] = {{"azimuth", 0.3 + pi / 2}};
    {
        Simulation sim(build_model(c));
        REQUIRE(sim.run().finished());
        CHECK(std::abs(sim.get("launch.downrange")) < 1e-9);
        CHECK(sim.get("launch.crossrange") == doctest::Approx(-range).epsilon(1e-9));
    }
    // From a launch point 100 m south of the start, along north.
    c["setup"]["initial_state"]["launch"] =
        json::parse(R"({"position": {"local": {"north": -100}}, "azimuth": 0})");
    {
        Simulation sim(build_model(c));
        CHECK(sim.get("launch.slant_range") == doctest::Approx(100.0));
        REQUIRE(sim.run().finished());
        const double north = range * std::cos(0.3) + 100.0;
        const double east = range * std::sin(0.3);
        CHECK(sim.get("launch.ground_range") ==
              doctest::Approx(std::hypot(north, east)).epsilon(1e-9));
        CHECK(sim.get("launch.downrange") == doctest::Approx(north).epsilon(1e-9));
        CHECK(sim.get("launch.crossrange") == doctest::Approx(east).epsilon(1e-9));
    }
    // A body that starts without an attitude (straight up, as a balloon) measures from north:
    // downrange is the distance north, crossrange the distance east.
    c["setup"]["initial_state"] = json::parse(R"({"velocity": {"ned": [3, 4, -10]}})");
    c["setup"]["stop"] = "time >= 1";
    {
        Simulation sim(build_model(c));
        CHECK(sim.get("launch.azimuth") == 0.0);
        REQUIRE(sim.run().finished());
        CHECK(sim.get("launch.downrange") == doctest::Approx(3.0).epsilon(1e-12));
        CHECK(sim.get("launch.crossrange") == doctest::Approx(4.0).epsilon(1e-12));
        CHECK(sim.get("launch.ground_range") == doctest::Approx(5.0).epsilon(1e-12));
    }
}

TEST_CASE("over the Earth, the launch azimuth comes from the starting attitude") {
    json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial", "epoch": "2027-06-01T12:00:00Z"},
      "setup": {"initial_state": {"position": {"geodetic": {"latitude": 1.07, "longitude": 0.27, "altitude": 10}}},
                "models": {"gravity": {"type": "j2"}}, "stop": "time >= 1"}})");
    auto azimuth = [&](const json& attitude) {
        json k = c;
        if (!attitude.is_null()) {
            k["setup"]["initial_state"]["attitude"] = attitude;
        }
        return Simulation(build_model(k)).get("launch.azimuth");
    };
    // No attitude: straight up, so north.
    CHECK(azimuth(json()) == 0.0);
    CHECK(azimuth(json::parse(R"({"launch": {"azimuth": 1.0, "elevation": 1.4}})")) == 1.0);
    // A vertical launch keeps the azimuth it is given.
    CHECK(azimuth(json::parse(
              R"({"launch": {"azimuth": 2.0, "elevation": 1.5707963267948966}})")) == 2.0);
    CHECK(azimuth(json::parse(R"({"euler": {"yaw": 0.4, "pitch": 0.1, "roll": 0.3}})")) == 0.4);
    // Other forms: the horizontal direction of the body's x axis.
    const Quat q = from_euler(EulerAngles{0.7, 0.2, 0.5});
    CHECK(azimuth({{"quaternion", {q.w, q.x, q.y, q.z}}}) == doctest::Approx(0.7).epsilon(1e-12));
    // Given, in any unit.
    c["setup"]["initial_state"]["launch"] =
        json::parse(R"({"azimuth": {"value": 95, "unit": "deg"}})");
    CHECK(azimuth(json::parse(R"({"launch": {"azimuth": 1.0, "elevation": 1.4}})")) ==
          doctest::Approx(95 * deg).epsilon(1e-15));

    // Mistakes.
    c["setup"]["initial_state"]["launch"] = 3;
    CHECK(has(setup_error(c), "expected an object with \"position\""));
    c["setup"]["initial_state"]["launch"] = json::parse(R"({"azimut": 1})");
    CHECK(has(setup_error(c), "unknown key 'azimut'"));
    c["setup"]["initial_state"]["launch"] = json::parse(R"({"position": {"local": {"north": 1}}})");
    CHECK(has(setup_error(c), "\"local\" positions are for a flat Earth"));
}

TEST_CASE("over the Earth, the ranges follow the ellipsoid from the launch point") {
    // A shot in vacuum, 2 km/s at azimuth 0.6, flies about 420 km; the rotating Earth turns it
    // to the right (in the northern hemisphere), so the crossrange grows positive.
    const json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial", "epoch": "2027-06-01T12:00:00Z"},
      "setup": {"initial_state": {"position": {"geodetic": {"latitude": 1.07, "longitude": 0.27, "altitude": 10}},
                                  "velocity": {"launch": {"speed": 2000, "azimuth": 0.6, "elevation": 0.8}}},
                "vehicle": {"mass": 100}, "models": {"gravity": {"type": "j2"}},
                "stop": "geo.altitude < 0"}})");
    Simulation sim(build_model(c));
    CHECK(sim.get("launch.ground_range") == doctest::Approx(0.0));
    REQUIRE(sim.run().finished());
    const Geodesic g{Ellipsoid{}};
    const double lat = sim.get("geo.latitude"), lon = sim.get("geo.longitude");
    const double ground = g.inverse(1.07, 0.27, lat, lon).distance;
    CHECK(ground > 4e5);
    CHECK(sim.get("launch.ground_range") == doctest::Approx(ground).epsilon(1e-13));
    const Geodesic::AlongAcross a = g.along_across(1.07, 0.27, 0.6, lat, lon);
    CHECK(sim.get("launch.downrange") == doctest::Approx(a.along).epsilon(1e-13));
    CHECK(sim.get("launch.crossrange") == doctest::Approx(a.across).epsilon(1e-12));
    CHECK(sim.get("launch.crossrange") > 0.0);
    CHECK(std::hypot(sim.get("launch.downrange"), sim.get("launch.crossrange")) ==
          doctest::Approx(ground).epsilon(1e-6));
    // The straight distance is shorter than the one along the curved ground.
    CHECK(sim.get("launch.slant_range") < ground);
}

TEST_CASE("a released body measures from the launch point of the vehicle it left") {
    const json c = json::parse(R"({"format_version": 1,
      "run": {"central_body": "earth", "integration_frame": "earth_inertial", "epoch": "2027-06-01T12:00:00Z"},
      "setup": {"vehicle": {"mass": 100},
                "models": {"gravity": {"type": "j2"}},
                "initial_state": {"position": {"geodetic": {"latitude": 0.6, "longitude": 0.2, "altitude": 20000}},
                                  "velocity": {"ned": [300, 150, -50]},
                                  "attitude": {"euler": {"yaw": 0.4, "pitch": 0.3, "roll": 0.2}}},
                "stop": "time >= 20"},
      "phases": [{"name": "before", "until": "time >= 10"},
                 {"name": "after", "releases": [{"name": "piece"}]}]})");
    Simulation sim(build_model(c));
    sim.advance_to(10.0);
    REQUIRE(sim.releases().size() == 1);
    const json& s = sim.releases()[0].at("initial_state");
    const json& p = s.at("launch").at("position").at("geodetic");
    CHECK(p.at("latitude").get<double>() == doctest::Approx(0.6).epsilon(1e-14));
    CHECK(p.at("longitude").get<double>() == doctest::Approx(0.2).epsilon(1e-14));
    CHECK(p.at("altitude").get<double>() == doctest::Approx(20000.0).epsilon(1e-9));
    CHECK(s.at("launch").at("azimuth").get<double>() == 0.4);

    json piece = c;
    piece.erase("phases");
    piece["run"]["epoch"] = sim.releases()[0].at("epoch");
    piece["setup"]["initial_state"] = s;
    Simulation flown(build_model(piece));
    CHECK(flown.get("launch.azimuth") == 0.4);
    for (const char* name :
         {"launch.ground_range", "launch.downrange", "launch.crossrange", "launch.slant_range"}) {
        INFO(name);
        CHECK(flown.get(name) == doctest::Approx(sim.get(name)).epsilon(1e-9));
    }
    CHECK(flown.get("launch.ground_range") > 3000.0);
}
