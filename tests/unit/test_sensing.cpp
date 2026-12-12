// Milestone 27: sensing between a group's members: sites, sensors, links with latency and
// dropouts.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>
#include <string>
#include <vector>

using namespace flukt;

namespace {

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// The same numbers, NaN where both are NaN.
bool same(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i] != b[i] && !(std::isnan(a[i]) && std::isnan(b[i]))) {
            return false;
        }
    }
    return true;
}

/// A body over a flat Earth without gravity, moving in a straight line.
json drifting(double north, double east, double altitude, double v_north, double v_east) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": { "vehicle": { "mass": 1 }, "integrator": { "rtol": 1e-12, "atol": 1e-12 } }
    })json");
    c["setup"]["initial_state"] = {
        {"position", {{"local", {{"north", north}, {"east", east}, {"altitude", altitude}}}}},
        {"velocity", {{"ned", {v_north, v_east, 0}}}}};
    return c;
}

/// A group of a target `a` moving north at 10 m/s from 1000 m north of a radar site at the
/// origin, 100 m up, and a body `b` that stands still.
json watched() {
    json g = {{"format_version", 1},
              {"kind", "group"},
              {"members",
               {{"a", {{"configuration", drifting(1000, 0, 100, 10, 0)}}},
                {"b", {{"configuration", drifting(0, 50, 100, 0, 0)}}}}},
              {"exchange", {{"every", 1.0}}},
              {"sites", {{"tower", {{"north", 0}, {"east", 0}, {"altitude", 0}}}}},
              {"sensors",
               {{"radar", {{"on", "tower"}, {"observes", "a"}, {"rate", 2}}}}}};
    return g;
}

} // namespace

TEST_CASE("a radar at a site measures the target's range and direction") {
    Group group = Group::from_config(watched());
    // At the start: 1000 m north, 100 m up.
    CHECK(group.get("radar.valid") == 1.0);
    CHECK(group.get("radar.true_range") == doctest::Approx(std::hypot(1000.0, 100.0)).epsilon(1e-14));
    CHECK(group.get("radar.true_azimuth") == doctest::Approx(0.0).epsilon(1e-14));
    CHECK(group.get("radar.true_elevation") == doctest::Approx(std::atan2(100.0, 1000.0)).epsilon(1e-14));
    // Without noise, the measurement is the truth.
    CHECK(group.get("radar.range") == group.get("radar.true_range"));
    CHECK(norm(vec(group.get_values("radar.position_fixed")) - Vec3{1000, 0, -100}) < 1e-9);
    // It measures twice a second; in between its values hold, and their age grows.
    group.advance_to(1.25);
    CHECK(group.get("radar.measured_at") == 1.0);
    CHECK(group.get("radar.age") == doctest::Approx(0.25).epsilon(1e-12));
    CHECK(norm(vec(group.get_values("radar.position_fixed")) - Vec3{1010, 0, -100}) < 1e-9);
    CHECK(group.get("radar.true_range_rate") == doctest::Approx(10.0 * 1010.0 / std::hypot(1010.0, 100.0)).epsilon(1e-12));
    CHECK(std::isnan(group.get("radar.range_rate"))); // not measured without range_rate_noise
}

TEST_CASE("a radar on the round Earth loses a target behind the horizon") {
    // On the equator, whose section is a circle of the equatorial radius: a site 30 m up sees a
    // target h up out to the angle acos(a / (a + 30)) + acos(a / (a + h)) from it.
    const double a = 6378137.0;
    const double h = 500.0;
    const double horizon = std::acos(a / (a + 30.0)) + std::acos(a / (a + h));
    for (double margin : {-1e-4, 1e-4}) {
        CAPTURE(margin);
        const double lon = horizon + margin;
        json target = json::parse(R"json({
            "format_version": 1,
            "run": { "central_body": "earth", "integration_frame": "earth_fixed" },
            "setup": { "vehicle": { "mass": 1 }, "initial_state": { "velocity": { "ned": [0, 0, 0] } } }
        })json");
        target["setup"]["initial_state"]["position"] = {
            {"geodetic", {{"latitude", 0}, {"longitude", lon}, {"altitude", h}}}};
        json other = target;
        other["setup"]["initial_state"]["position"]["geodetic"]["longitude"] = 0.1;
        json g = {{"format_version", 1},
                  {"kind", "group"},
                  {"members", {{"a", {{"configuration", target}}}, {"b", {{"configuration", other}}}}},
                  {"exchange", {{"every", 1.0}}},
                  {"sites", {{"tower", {{"latitude", 0}, {"longitude", 0}, {"altitude", 30}}}}},
                  {"sensors", {{"radar", {{"on", "tower"}, {"observes", "a"}, {"rate", 1}}}}}};
        Group group = Group::from_config(g);
        CHECK(group.get("radar.visible") == (margin < 0 ? 1.0 : 0.0));
        // The elevation near the horizon is a little below zero, the Earth's curve.
        CHECK(group.get("radar.true_elevation") < 0.0);
        CHECK(group.get("radar.true_range") == doctest::Approx(norm(
            vec(group.get_values("a.geo.position_fixed")) - vec(group.get_values("tower.position_fixed")))).epsilon(1e-14));
    }
}

TEST_CASE("a radar's noise has the spread its definition gives, from its seed") {
    json g = watched();
    g["sensors"]["radar"]["rate"] = 20;
    g["sensors"]["radar"]["range_noise"] = "1 + 0.01 * radar.true_range"; // some 11 m at 1 km
    g["sensors"]["radar"]["azimuth_noise"] = 0.002;
    g["sensors"]["radar"]["range_bias"] = 3.0;
    g["stop"] = "time >= 100";
    g["record"] = {{"r", {{"variables", {"radar.range", "radar.true_range", "radar.azimuth"}},
                          {"every", 0.05}}}};
    Group group = Group::from_config(g);
    REQUIRE(group.run().finished());
    const Recording& r = group.results("r");
    double mean = 0.0, sq = 0.0, az = 0.0;
    std::size_t n = 0;
    // Rows at the measurement times show the values from before (as for a controller), so
    // the measurement of row i is in row i + 1.
    for (std::size_t i = 0; i + 1 < r.rows(); ++i) {
        const double truth = r.column("radar.true_range")[i + 1];
        const double sd = 1.0 + 0.01 * truth;
        const double e = (r.column("radar.range")[i + 1] - truth - 3.0) / sd;
        mean += e;
        sq += e * e;
        az += r.column("radar.azimuth")[i + 1] * r.column("radar.azimuth")[i + 1];
        ++n;
    }
    mean /= static_cast<double>(n);
    const double sd = std::sqrt(sq / static_cast<double>(n) - mean * mean);
    const double az_sd = std::sqrt(az / static_cast<double>(n));
    MESSAGE(n << " measurements: normalised error mean " << mean << ", spread " << sd
              << ", azimuth spread " << az_sd);
    CHECK(n > 1900);
    CHECK(std::abs(mean) < 3.0 / std::sqrt(static_cast<double>(n)));
    CHECK(sd == doctest::Approx(1.0).epsilon(0.05));
    CHECK(az_sd == doctest::Approx(0.002).epsilon(0.05));
    // The same seed gives the same numbers; another gives others.
    Group again = Group::from_config(g);
    REQUIRE(again.run().finished());
    CHECK(same(again.results("r").column("radar.range"), r.column("radar.range")));
    g["seed"] = 2;
    Group other = Group::from_config(g);
    REQUIRE(other.run().finished());
    CHECK(!same(other.results("r").column("radar.range"), r.column("radar.range")));
}

TEST_CASE("a radar sees only within its range, field of view and probability of detection") {
    // A maximum range the target leaves at 1505 m (after about 50 s north).
    json g = watched();
    g["sensors"]["radar"]["max_range"] = 1505.0;
    Group group = Group::from_config(g);
    group.advance_to(60.0);
    CHECK(group.get("radar.valid") == 0.0);
    CHECK(group.get("radar.visible") == 0.0);
    const double last = group.get("radar.measured_at");
    CHECK(last == 50.0); // 1503.3 m away then; 1508.3 m half a second later
    CHECK(group.get("radar.age") == doctest::Approx(60.0 - last).epsilon(1e-12));
    // The last measurement holds while the truth goes on.
    CHECK(group.get("radar.range") == doctest::Approx(std::hypot(1000.0 + 10 * last, 100.0)).epsilon(1e-12));
    CHECK(group.get("radar.true_range") > 1505.0);
    // A sensor on b looking east sees nothing of a, which is north of it.
    json fov = watched();
    fov["sensors"]["eye"] = {{"on", "b"}, {"observes", "a"}, {"rate", 1}, {"frame", "local"},
                             {"boresight", {0, 1, 0}}, {"field_of_view", 0.5}};
    Group looking = Group::from_config(fov);
    CHECK(looking.get("eye.visible") == 0.0);
    fov["sensors"]["eye"]["boresight"] = {1, 0, 0};
    CHECK(Group::from_config(fov).get("eye.visible") == 1.0);
    // Half the time detected.
    json half = watched();
    half["sensors"]["radar"]["rate"] = 50;
    half["sensors"]["radar"]["detection_probability"] = 0.5;
    half["stop"] = "time >= 40";
    half["record"] = {{"r", {{"variables", {"radar.valid"}}, {"every", 0.02}}}};
    Group detecting = Group::from_config(half);
    REQUIRE(detecting.run().finished());
    double seen = 0.0;
    const std::vector<double>& valid = detecting.results("r").column("radar.valid");
    for (double v : valid) {
        seen += v;
    }
    const double fraction = seen / static_cast<double>(valid.size());
    MESSAGE("detected " << fraction << " of " << valid.size() << " measurements");
    CHECK(std::abs(fraction - 0.5) < 3.0 * 0.5 / std::sqrt(static_cast<double>(valid.size())));
}

TEST_CASE("links from a sensor are delivered as it measures, with latency and dropouts") {
    json g = watched();
    json& b = g["members"]["b"]["configuration"];
    b["setup"]["variables"] = {{"seen", {{"initial", {0, 0, 0}}}}};
    g["links"] = {{"b.seen", {{"from", "radar.position_fixed"}, {"latency", 0.25}}}};
    Group group = Group::from_config(g);
    // Measured at 0, 0.5 and 1.0 s; each delivered a quarter second later.
    group.advance_to(1.3);
    CHECK(norm(vec(group.get_values("b.seen")) - Vec3{1010, 0, -100}) < 1e-9);
    group.advance_to(1.6);
    CHECK(norm(vec(group.get_values("b.seen")) - Vec3{1010, 0, -100}) < 1e-9);
    group.advance_to(1.8);
    CHECK(norm(vec(group.get_values("b.seen")) - Vec3{1015, 0, -100}) < 1e-9);
    // A saved group, with values on their way, continues as the original.
    const json saved = group.save();
    Group restored = Group::restore(g, "", saved);
    group.advance_to(30.0);
    restored.advance_to(30.0);
    CHECK(restored.get_values("b.seen") == group.get_values("b.seen"));
    // Dropouts: of 2000 values sent, some 30 % never arrive.
    json lossy = watched();
    lossy["members"]["b"]["configuration"]["setup"]["variables"] = {{"seen", {{"initial", {0, 0, 0}}}}};
    lossy["sensors"]["radar"]["rate"] = 20;
    lossy["links"] = {{"b.seen", {{"from", "radar.position_fixed"}, {"dropouts", 0.3}}}};
    lossy["stop"] = "time >= 100";
    lossy["record"] = {{"r", {{"variables", {"b.seen"}}, {"every", 0.05}}}};
    Group dropping = Group::from_config(lossy);
    REQUIRE(dropping.run().finished());
    const std::vector<double>& seen = dropping.results("r").column("b.seen.x");
    std::size_t arrived = 0;
    for (std::size_t i = 1; i < seen.size(); ++i) {
        arrived += seen[i] != seen[i - 1] ? 1 : 0;
    }
    const double fraction = static_cast<double>(arrived) / static_cast<double>(seen.size() - 1);
    MESSAGE("arrived " << fraction << " of " << seen.size() - 1 << " values");
    CHECK(std::abs(fraction - 0.7) < 3.0 * std::sqrt(0.21 / static_cast<double>(seen.size())));
    // What cannot be.
    json bad = g;
    bad["links"]["b.seen"]["coupling"] = "continuous";
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("as it measures"));
    bad["links"]["b.seen"] = {{"from", "a.geo.position_fixed"}, {"coupling", "continuous"},
                              {"latency", 1}};
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("no latency"));
    bad = watched();
    bad["sensors"]["radar"]["observes"] = "tower";
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("another member"));
    bad = watched();
    bad["sensors"]["radar"]["frame"] = "body";
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("a site's sensor"));
}

TEST_CASE("a sensor on a member sees what the group's relative geometry says") {
    // Two satellites in different orbits under J2; a sensor on a observes b in each frame that
    // a pair has too, and agrees with the pair's position and range rate.
    auto satellite = [](double radius, const Vec3& offset, const Vec3& velocity) {
        const double v = std::sqrt(earth_mu / radius);
        json c = json::parse(R"json({
            "format_version": 1,
            "run": { "central_body": "earth", "epoch": "2027-03-01T00:00:00Z",
                     "earth_orientation": "simple" },
            "setup": { "vehicle": { "mass": 100 }, "models": { "gravity": { "type": "j2" } },
                       "integrator": { "method": "dop853", "rtol": 1e-12, "atol": 1e-9 } }
        })json");
        c["setup"]["initial_state"] = {
            {"position", {{"cartesian", {radius + offset.x, offset.y, offset.z}}, {"frame", "inertial"}}},
            {"velocity", {{"cartesian", {velocity.x, v + velocity.y, velocity.z}}, {"frame", "inertial"}}}};
        return c;
    };
    json g = {{"format_version", 1},
              {"kind", "group"},
              {"members",
               {{"a", {{"configuration", satellite(7000e3, {}, {0, 100, 900})}}},
                {"b", {{"configuration", satellite(7000e3, {3000, -2000, 1000}, {2, 90, 905})}}}}},
              {"exchange", {{"every", 1.0}}}};
    for (const char* frame : {"lvlh", "inertial", "fixed"}) {
        g["relative"][std::string("p_") + frame] = {{"from", "a"}, {"to", "b"}, {"frame", frame}};
        g["sensors"][std::string("s_") + frame] = {{"on", "a"}, {"observes", "b"}, {"rate", 1},
                                                   {"frame", frame}};
    }
    Group group = Group::from_config(g);
    group.advance_to(100.0);
    for (const std::string frame : {"lvlh", "inertial", "fixed"}) {
        CAPTURE(frame);
        const Vec3 seen = vec(group.get_values("s_" + frame + ".true_position"));
        const Vec3 pair = vec(group.get_values("p_" + frame + ".position"));
        CHECK(norm(seen - pair) < 1e-6);
        CHECK(group.get("s_" + frame + ".true_range_rate") ==
              doctest::Approx(group.get("p_" + frame + ".range_rate")).epsilon(1e-10));
        CHECK(group.get("s_" + frame + ".true_azimuth") ==
              doctest::Approx(group.get("p_" + frame + ".azimuth")).epsilon(1e-12));
        CHECK(group.get("s_" + frame + ".true_elevation") ==
              doctest::Approx(group.get("p_" + frame + ".elevation")).epsilon(1e-10));
    }
}

TEST_CASE("losing a track is an event at the moment of the measurement") {
    // The radar's range ends at 1505 m: the measurement at 50.5 s is the first without the
    // target. Events, the stop condition and joins see it at that moment.
    json g = watched();
    g["sensors"]["radar"]["max_range"] = 1505.0;
    g["members"]["b"]["configuration"]["setup"]["variables"]["flag"] = {{"initial", 0.0}};
    g["events"] = {{"lost", {{"when", "radar.valid < 0.5"}, {"message", "radar lost a"}}},
                   {"mark", {{"when", "radar.valid < 0.5"}, {"set", {{"b.flag", 1.0}}}}}};
    g["members"]["c"] = {{"configuration", drifting(0, -50, 100, 0, 0)},
                         {"joins", {{"when", "radar.age > 0.75"}}}};
    g["stop"] = "time >= 60";
    Group group = Group::from_config(g);
    REQUIRE(group.run().finished());
    double lost = -1.0, marked = -1.0, joined = -1.0;
    for (const LogEntry& e : group.events()) {
        if (e.text == "radar lost a") {
            lost = e.time;
        }
        if (e.text.find("event 'mark'") != std::string::npos) {
            marked = e.time;
        }
        if (e.text.find("'c' joined") != std::string::npos) {
            joined = e.time;
        }
    }
    CHECK(lost == 50.5);
    CHECK(marked == 50.5);
    CHECK(group.get("b.flag") == 1.0);
    // The age grows between measurements, so c joins as it passes 0.75 s, inside an interval.
    CHECK(joined == doctest::Approx(50.75).epsilon(1e-12));
    // A stop condition on the sensor ends the group at that moment.
    json s = watched();
    s["sensors"]["radar"]["max_range"] = 1505.0;
    s["stop"] = "radar.valid < 0.5";
    Group stopping = Group::from_config(s);
    REQUIRE(stopping.run().finished());
    CHECK(stopping.time() == 50.5);
}

TEST_CASE("the links of a message arrive together or not at all") {
    // The radar's position and the time it was measured, sent as one message with dropouts:
    // each message that arrives has the position measured at the time it carries.
    auto group_of = [](bool one_message) {
        json g = watched();
        g["members"]["b"]["configuration"]["setup"]["variables"] = {
            {"track_position", {{"initial", {0, 0, 0}}}}, {"track_time", {{"initial", -1.0}}}};
        g["sensors"]["radar"]["rate"] = 10;
        json link = {{"latency", 0.05}, {"dropouts", 0.4}};
        if (one_message) {
            link["message"] = "track";
        }
        g["links"]["b.track_position"] = link;
        g["links"]["b.track_position"]["from"] = "radar.position_fixed";
        g["links"]["b.track_time"] = link;
        g["links"]["b.track_time"]["from"] = "radar.measured_at";
        g["stop"] = "time >= 60";
        g["record"] = {{"r", {{"variables", {"b.track_position", "b.track_time"}}, {"every", 0.1}}}};
        return g;
    };
    auto worst_of = [](const Group& group, std::size_t& messages) {
        const Recording& r = group.results("r");
        double worst = 0.0;
        double last = -1.0;
        messages = 0;
        for (std::size_t i = 0; i < r.rows(); ++i) {
            const double t = r.column("b.track_time")[i];
            if (t < 0.0) {
                continue;
            }
            messages += t != last ? 1 : 0;
            last = t;
            // a was 1000 + 10 t north of the radar when measured.
            worst = std::max(worst, std::abs(r.column("b.track_position.x")[i] - (1000.0 + 10.0 * t)));
        }
        return worst;
    };
    Group together = Group::from_config(group_of(true));
    REQUIRE(together.run().finished());
    std::size_t messages = 0;
    CHECK(worst_of(together, messages) < 1e-9);
    MESSAGE(messages << " of 600 messages arrived");
    CHECK(std::abs(static_cast<double>(messages) - 360.0) < 3.0 * std::sqrt(600 * 0.24));
    // As separate links, each with its own dropouts, the position and time part ways.
    Group apart = Group::from_config(group_of(false));
    REQUIRE(apart.run().finished());
    CHECK(worst_of(apart, messages) > 1.0);
    // What a message cannot be.
    json bad = group_of(true);
    bad["links"]["b.track_time"]["latency"] = 0.1;
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("same latency and dropouts"));
    bad = group_of(true);
    bad["links"]["b.track_time"]["from"] = "time";
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("from the same sensor"));
    bad = group_of(true);
    bad["links"]["b.track_time"] = {{"from", "a.time"}, {"coupling", "continuous"}, {"message", "track"}};
    CHECK_THROWS_WITH((void)Group::from_config(bad), doctest::Contains("no latency, dropouts or message"));
}
