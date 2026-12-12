// Milestone 26: groups of simulations.

#include <flukt/flukt.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <cstdio>
#include <memory>
#include <set>
#include <string>
#include <vector>

using namespace flukt;

namespace {

Vec3 vec(const std::vector<double>& v) {
    return {v[0], v[1], v[2]};
}

/// A satellite on a circular orbit of radius `radius` in the equatorial plane, about a point
/// mass, starting on the x axis and moving along y; with `offset` and `velocity` added (m,
/// m/s, inertial frame).
json satellite(double radius, const Vec3& offset = {}, const Vec3& velocity = {}) {
    const double v = std::sqrt(earth_mu / radius);
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "earth" },
        "setup": {
            "vehicle": { "mass": 100 },
            "models": { "gravity": { "type": "point_mass" } },
            "integrator": { "method": "dop853", "rtol": 1e-13, "atol": 1e-9 }
        }
    })json");
    c["setup"]["initial_state"] = {
        {"position", {{"cartesian", {radius + offset.x, offset.y, offset.z}}, {"frame", "inertial"}}},
        {"velocity",
         {{"cartesian", {velocity.x, v + velocity.y, velocity.z}}, {"frame", "inertial"}}}};
    return c;
}

json group_of(const json& a, const json& b) {
    json g = {{"format_version", 1},
              {"kind", "group"},
              {"members", {{"a", {{"configuration", a}}}, {"b", {{"configuration", b}}}}},
              {"exchange", {{"every", 1.0}}}};
    return g;
}

} // namespace

TEST_CASE("a group's members that do not interact fly as they do alone") {
    const json a = satellite(7000e3);
    const json b = satellite(7100e3, {0, 0, 0}, {0, 0, 50});
    Group group = Group::from_config(group_of(a, b));
    group.advance_to(600.0);
    // Alone, stepped to the same times.
    for (const char* name : {"a", "b"}) {
        CAPTURE(name);
        Simulation alone = Simulation::from_config(std::string(name) == "a" ? a : b);
        for (int k = 1; k <= 600; ++k) {
            alone.advance_to(k);
        }
        const std::vector<double> mine = group.member(name).get_values("state.position");
        CHECK(alone.get_values("state.position") == mine);
        CHECK(alone.get_values("state.velocity") == group.member(name).get_values("state.velocity"));
        CHECK(group.get_values(std::string(name) + ".state.position") == mine);
    }
    CHECK(group.time() == 600.0);
    CHECK(group.get("time") == 600.0);
    CHECK(group.member_names() == std::vector<std::string>{"a", "b"});
}

TEST_CASE("held links give what a program that passes the values by hand gives") {
    // b is pushed towards where a was at the last exchange.
    json a = satellite(7000e3);
    json b = satellite(7000e3, {0, -1000, 0});
    b["setup"]["variables"] = {{"target", {{"initial", {0, 0, 0}}}}};
    b["setup"]["models"]["push"] = {
        {"type", "force"},
        {"frame", "integration"},
        {"components",
         {"1e-3 * (target.x - state.position.x)", "1e-3 * (target.y - state.position.y)",
          "1e-3 * (target.z - state.position.z)"}}};
    json g = group_of(a, b);
    g["links"] = {{"b.target", {{"from", "a.state.position"}}}};
    Group group = Group::from_config(g);
    group.advance_to(300.0);
    // By hand: at each exchange, both advance, then b is told where a is.
    Simulation sa = Simulation::from_config(a);
    Simulation sb = Simulation::from_config(b);
    sb.set_values("target", sa.get_values("state.position"));
    for (int k = 1; k <= 300; ++k) {
        sa.advance_to(k);
        sb.advance_to(k);
        sb.set_values("target", sa.get_values("state.position"));
    }
    CHECK(group.member("b").get_values("state.position") == sb.get_values("state.position"));
    CHECK(group.member("b").get_values("target") == sb.get_values("target"));
    // The link made a difference.
    Simulation unlinked = Simulation::from_config(b);
    unlinked.advance_to(300.0);
    CHECK(norm(vec(unlinked.get_values("state.position")) - vec(sb.get_values("state.position"))) > 1.0);
}

TEST_CASE("the relative geometry: velocities are the rates of the positions in every frame") {
    // Two satellites in different, inclined orbits, a few kilometres apart; b has a body that
    // turns (six degrees of freedom); the Earth turns and integrates in either frame.
    json a = satellite(7000e3, {0, 0, 0}, {0, 300, 900});
    json b = satellite(7000e3, {2000, -3000, 1500}, {3, 280, 905});
    a["run"]["epoch"] = "2027-03-01T00:00:00Z";
    b["run"]["epoch"] = "2027-03-01T00:00:00Z";
    a["run"]["earth_orientation"] = "simple";
    b["run"]["earth_orientation"] = "simple";
    a["setup"]["models"]["gravity"]["type"] = "j2";
    b["setup"]["models"]["gravity"]["type"] = "j2";
    a["run"]["integration_frame"] = "earth_fixed";
    a["setup"]["motion"] = "6dof";
    a["setup"]["vehicle"]["inertia"] = {10, 12, 15};
    a["setup"]["initial_state"]["attitude"] = {{"inertial", {{"yaw", 0.3}, {"pitch", 0.2}, {"roll", 0.1}}}};
    a["setup"]["initial_state"]["angular_velocity"] = {{"inertial", {0.01, -0.02, 0.015}}};
    json g = group_of(a, b);
    g["exchange"]["every"] = 0.25;
    for (const char* frame : {"inertial", "fixed", "lvlh", "body"}) {
        g["relative"][std::string("in_") + frame] = {{"from", "a"}, {"to", "b"}, {"frame", frame}};
    }
    Group group = Group::from_config(g);
    // The group at 100 s and at a quarter and a half second either side.
    std::vector<Group> at;
    for (double t : {99.5, 99.75, 100.0, 100.25, 100.5}) {
        at.push_back(group);
        at.back().advance_to(t);
    }
    for (const std::string frame : {"inertial", "fixed", "lvlh", "body"}) {
        CAPTURE(frame);
        const std::string p = "in_" + frame;
        const Group& now = at[2];
        const Vec3 r = vec(now.get_values(p + ".position"));
        const Vec3 v = vec(now.get_values(p + ".velocity"));
        // Central differences over half a second and a quarter, combined to cancel their
        // leading error (Richardson): accurate to some 1e-6 here, where the body turns at
        // 0.027 rad/s.
        auto rate = [&](auto value) {
            const auto wide = (value(at[4]) - value(at[0])) / 1.0;
            const auto narrow = (value(at[3]) - value(at[1])) / 0.5;
            return (narrow * 4.0 - wide) / 3.0;
        };
        const Vec3 dr = rate([&](const Group& x) { return vec(x.get_values(p + ".position")); });
        MESSAGE(frame << ": velocity " << v.x << " " << v.y << " " << v.z << ", difference "
                      << norm(dr - v));
        CHECK(norm(dr - v) < 1e-6 * norm(v) + 1e-6);
        CHECK(now.get(p + ".range") > 3000.0);
        CHECK(now.get(p + ".range") < 8000.0);
        CHECK(now.get(p + ".range") == doctest::Approx(norm(r)).epsilon(1e-14));
        CHECK(now.get(p + ".range_rate") == doctest::Approx(dot(r, v) / norm(r)).epsilon(1e-12));
        CHECK(now.get(p + ".closing_speed") == -now.get(p + ".range_rate"));
        CHECK(norm(vec(now.get_values(p + ".direction")) - r / norm(r)) < 1e-15);
        // The angles' rates, against differences too.
        const double daz = rate([&](const Group& x) { return x.get(p + ".azimuth"); });
        const double del = rate([&](const Group& x) { return x.get(p + ".elevation"); });
        CHECK(now.get(p + ".azimuth_rate") == doctest::Approx(daz).epsilon(1e-6));
        CHECK(now.get(p + ".elevation_rate") == doctest::Approx(del).epsilon(1e-6));
        CHECK(now.get(p + ".line_of_sight_rate") ==
              doctest::Approx(norm(cross(r, v)) / dot(r, r)).epsilon(1e-12));
        // The range is the same in every frame.
        CHECK(now.get(p + ".range") == doctest::Approx(now.get("in_inertial.range")).epsilon(1e-13));
        CHECK(now.get(p + ".range_rate") ==
              doctest::Approx(now.get("in_inertial.range_rate")).epsilon(1e-9));
    }
}

TEST_CASE("relative motion in the local orbit frame follows Clohessy and Wiltshire's equations") {
    // A target on a circular orbit about a point mass, and a chaser that starts d higher (and so
    // drifts back) with no velocity relative to the target's local orbit frame. In the frame
    // (x along the motion, y against the angular momentum, z towards the centre) the linear
    // solution is z = -(4 - 3 cos nt) d, x = 6 (sin nt - nt) d. The difference from the full
    // motion grows as the square of d.
    const double radius = 7000e3;
    const double n = std::sqrt(earth_mu / (radius * radius * radius));
    const double t = 1500.0;
    double previous = 0.0;
    for (double d : {100.0, 200.0}) {
        CAPTURE(d);
        // Zero velocity in the rotating frame: the inertial velocity is n x the offset.
        json g = group_of(satellite(radius), satellite(radius, {d, 0, 0}, {0, n * d, 0}));
        g["relative"] = {{"approach", {{"from", "a"}, {"to", "b"}, {"frame", "lvlh"}}}};
        Group group = Group::from_config(g);
        CHECK(norm(vec(group.get_values("approach.position")) - Vec3{0, 0, -d}) < 1e-6);
        CHECK(norm(vec(group.get_values("approach.velocity"))) < 1e-9);
        group.advance_to(t);
        const Vec3 cw{6.0 * (std::sin(n * t) - n * t) * d, 0.0, -(4.0 - 3.0 * std::cos(n * t)) * d};
        const double error = norm(vec(group.get_values("approach.position")) - cw);
        MESSAGE("d = " << d << " m: Clohessy-Wiltshire within " << error << " m after " << t << " s");
        CHECK(error < 1e-3 * d);
        if (previous > 0.0) {
            CHECK(error / previous == doctest::Approx(4.0).epsilon(0.05));
        }
        previous = error;
    }
}

TEST_CASE("a group stops at its condition, or when its members' runs have ended") {
    json a = satellite(7000e3);
    json b = satellite(7000e3, {0, -1000, 0});
    a["setup"]["stop"] = "time >= 120.5";
    b["setup"]["stop"] = "time >= 200";
    // Without a stop of its own, the group ends when both have.
    Group both = Group::from_config(group_of(a, b));
    REQUIRE(both.run().finished());
    CHECK(both.time() == 200.0);
    CHECK(both.member("a").time() == 120.5);
    CHECK(both.status().message == "every member's run has ended");
    bool logged = false;
    for (const LogEntry& e : both.events()) {
        logged = logged || (e.text.find("member 'a' ended") == 0 && e.time == 120.5);
    }
    CHECK(logged);
    // A condition on the geometry, checked at the exchanges.
    json g = group_of(a, b);
    g["relative"] = {{"gap", {{"from", "a"}, {"to", "b"}}}};
    g["stop"] = "gap.range > 1000.5";
    Group near = Group::from_config(g);
    near.advance_to(100.0);
    CHECK(near.status().running());
    // A stop at a time lands on it, between exchanges too.
    g["stop"] = "time >= 42.25";
    Group timed = Group::from_config(g);
    REQUIRE(timed.run().finished());
    CHECK(timed.time() == 42.25);
    CHECK(timed.member("b").time() == 42.25);
    // A group that nothing ends is refused by run().
    json open = group_of(satellite(7000e3), satellite(7100e3));
    Group never = Group::from_config(open);
    CHECK_THROWS_WITH(never.run(), doctest::Contains("never ends"));
}

TEST_CASE("a group's recorders record on its exchanges, in units of their own") {
    json g = group_of(satellite(7000e3), satellite(7000e3, {0, -1000, 0}));
    g["relative"] = {{"gap", {{"from", "a"}, {"to", "b"}}}};
    g["stop"] = "time >= 60";
    g["record"] = {{"track",
                    {{"variables", {"time", "gap.range", "b.geo.altitude", "gap.position"}},
                     {"every", 10},
                     {"units", {{"gap.range", "km"}}}}}};
    Group group = Group::from_config(g);
    REQUIRE(group.run().finished());
    const Recording& r = group.results("track");
    CHECK(r.columns == std::vector<std::string>{"time", "gap.range", "b.geo.altitude",
                                                "gap.position.x", "gap.position.y",
                                                "gap.position.z"});
    CHECK(r.units[1] == "km");
    CHECK(r.column("time") == std::vector<double>{0, 10, 20, 30, 40, 50, 60});
    CHECK(r.column("gap.range").back() == doctest::Approx(group.get("gap.range") / 1000).epsilon(1e-15));
    const ResultTable t = group.recording_table("track");
    CHECK(t.provenance.at("members").contains("a"));
    CHECK(t.provenance.contains("group_sha256"));
}

TEST_CASE("a group refuses members of different worlds, and links it cannot make") {
    const json a = satellite(7000e3);
    json b = satellite(7100e3);
    b["run"]["central_body"] = "moon";
    auto refused = [](const json& g, const char* text) {
        CHECK_THROWS_WITH((void)Group::from_config(g), doctest::Contains(text));
    };
    refused(group_of(a, b), "central body");
    b = satellite(7100e3);
    b["run"]["epoch"] = "2027-03-01T00:00:00Z";
    refused(group_of(a, b), "epoch");
    b = satellite(7100e3);
    b["run"]["integration_frame"] = "earth_fixed";
    b["setup"]["variables"] = {{"target", {{"initial", {0, 0, 0}}}}, {"gain", "2"}};
    json g = group_of(a, b);
    g["links"] = {{"b.target", {{"from", "a.state.position"}}}};
    refused(g, "integration frame of 'a'");
    g["links"] = {{"b.target", {{"from", "a.inertial.position"}}}};
    CHECK_NOTHROW((void)Group::from_config(g));
    g["links"] = {{"b.gain", "a.geo.altitude"}};
    refused(g, "stored variable");
    g["links"] = {{"b.target", "a.geo.altitude"}};
    refused(g, "has 1 values");
    g["links"] = {{"c.target", "a.geo.altitude"}};
    refused(g, "'c' is not a member");
    g["links"] = {{"b.target", "a.no_such"}};
    refused(g, "no group variable 'a.no_such'");
    g.erase("links");
    g["relative"] = {{"a", {{"from", "a"}, {"to", "b"}}}};
    refused(g, "names a member already");
    g["relative"] = {{"p", {{"from", "a"}, {"to", "a"}}}};
    refused(g, "two different members");
    g.erase("relative");
    g["kind"] = "vehicle";
    refused(g, "\"kind\": \"group\"");
}

TEST_CASE("a group fails when a member fails, and says which") {
    json a = satellite(7000e3);
    json b = satellite(7000e3, {0, -1000, 0});
    b["setup"]["variables"] = {{"x", "1 / (time - 30.25)"}};
    b["setup"]["models"]["push"] = {{"type", "force"}, {"frame", "integration"},
                                    {"components", {"0", "0", "sqrt(-x)"}}};
    Group group = Group::from_config(group_of(a, b));
    group.advance_to(100.0);
    CHECK(group.status().failed());
    CHECK(group.status().message.find("member 'b' failed") == 0);
    CHECK(group.time() <= 31.0);
}

namespace {

/// A body in empty space over a flat Earth (no gravity), moving in a straight line.
json drifting(double north, double east, double v_north, double v_east) {
    json c = json::parse(R"json({
        "format_version": 1,
        "run": { "central_body": "flat_earth" },
        "setup": {
            "vehicle": { "mass": 1 },
            "integrator": { "rtol": 1e-12, "atol": 1e-12 }
        }
    })json");
    c["setup"]["initial_state"] = {
        {"position", {{"local", {{"north", north}, {"east", east}, {"altitude", 1000}}}}},
        {"velocity", {{"ned", {v_north, v_east, 0}}}}};
    return c;
}

/// a moves north at 10 m/s from the origin, b east at 10 m/s from 500 m north and 600 m west:
/// their distance is least, 70.7 m, at 55 s, and is 100 m at 50 s.
json crossing() {
    json g = group_of(drifting(0, 0, 10, 0), drifting(500, -600, 0, 10));
    g["exchange"]["every"] = 3.0;
    g["relative"] = {{"gap", {{"from", "a"}, {"to", "b"}, {"frame", "fixed"}}}};
    return g;
}

} // namespace

TEST_CASE("a group records between its exchanges as its members would") {
    json a = satellite(7000e3);
    json b = satellite(7000e3, {0, -1000, 0});
    b["setup"]["record"] = {{"own", {{"variables", {"time", "geo.altitude", "state.position"}},
                                     {"every", 0.25}}}};
    json g = group_of(a, b);
    g["record"] = {{"fine", {{"variables", {"time", "b.geo.altitude", "b.state.position"}},
                             {"every", 0.25}}}};
    g["stop"] = "time >= 10";
    Group group = Group::from_config(g);
    REQUIRE(group.run().finished());
    const Recording& mine = group.results("fine");
    const Recording& own = group.member("b").results("own");
    REQUIRE(mine.rows() == 41);
    CHECK(mine.column("time") == own.column("time"));
    CHECK(mine.column("b.geo.altitude") == own.column("geo.altitude"));
    CHECK(mine.column("b.state.position.y") == own.column("state.position.y"));
}

TEST_CASE("a continuous link gives the source at every moment") {
    // b is pulled towards a, which flies a circular orbit known in closed form. With the link
    // continuous, b flies as if it computed a's position itself; held for a second, it does not.
    const double radius = 7000e3;
    const double n = std::sqrt(earth_mu / (radius * radius * radius));
    json a = satellite(radius);
    json b = satellite(radius, {0, -2000, 0});
    b["setup"]["variables"] = {{"target", {{"initial", {0, 0, 0}}}}};
    b["setup"]["models"]["pull"] = {
        {"type", "force"},
        {"frame", "integration"},
        {"components",
         {"1e-2 * (target.x - state.position.x)", "1e-2 * (target.y - state.position.y)",
          "1e-2 * (target.z - state.position.z)"}}};
    json g = group_of(a, b);
    g["links"] = {{"b.target", {{"from", "a.state.position"}, {"coupling", "continuous"}}}};
    Group group = Group::from_config(g);
    group.advance_to(300.0);
    // The same pull towards the closed-form orbit.
    json alone = b;
    char r[64], w[64];
    std::snprintf(r, sizeof r, "%.17g", radius);
    std::snprintf(w, sizeof w, "%.17g", n);
    alone["setup"]["variables"]["target"] = {std::string(r) + " * cos(" + w + " * time)",
                                             std::string(r) + " * sin(" + w + " * time)", "0"};
    Simulation reference = Simulation::from_config(alone);
    reference.advance_to(300.0);
    const double continuous = norm(vec(group.member("b").get_values("state.position")) -
                                   vec(reference.get_values("state.position")));
    g["links"]["b.target"]["coupling"] = "hold";
    Group held = Group::from_config(g);
    held.advance_to(300.0);
    const double hold = norm(vec(held.member("b").get_values("state.position")) -
                             vec(reference.get_values("state.position")));
    MESSAGE("b against the closed form after 300 s: continuous " << continuous << " m, held "
                                                                  << hold << " m");
    CHECK(continuous < 1e-4);
    CHECK(hold > 1e3 * continuous);
    // b reads a, so it comes after it; its target is a definition the group fills.
    CHECK(group.member_names() == std::vector<std::string>{"a", "b"});
    CHECK(group.member("b").model().vars[group.member("b").var("target").variable].origin ==
          Origin::defined);
    // A copy reads its own members, and continues as the original does.
    Group copy = group;
    copy.advance_to(400.0);
    group.advance_to(400.0);
    CHECK(copy.member("b").get_values("state.position") ==
          group.member("b").get_values("state.position"));
}

TEST_CASE("continuous links that go round in a circle are refused") {
    json a = satellite(7000e3);
    json b = satellite(7100e3);
    a["setup"]["variables"] = {{"x", {{"initial", 0}}}};
    b["setup"]["variables"] = {{"x", {{"initial", 0}}}};
    json g = group_of(a, b);
    g["links"] = {{"a.x", {{"from", "b.geo.altitude"}, {"coupling", "continuous"}}},
                  {"b.x", {{"from", "a.geo.altitude"}, {"coupling", "continuous"}}}};
    CHECK_THROWS_WITH((void)Group::from_config(g), doctest::Contains("round in a circle"));
    g["links"] = {{"a.x", {{"from", "a.geo.altitude"}, {"coupling", "continuous"}}}};
    CHECK_THROWS_WITH((void)Group::from_config(g), doctest::Contains("cannot read the member"));
}

TEST_CASE("events between members happen at their own times, inside the exchange intervals") {
    json g = crossing();
    g["events"] = {{"closest", {{"when", "gap.range_rate > 0"}}}};
    g["stop"] = "time >= 70";
    Group group = Group::from_config(g);
    REQUIRE(group.run().finished());
    double closest = -1.0;
    for (const LogEntry& e : group.events()) {
        if (e.text.find("event 'closest'") == 0) {
            closest = e.time;
        }
    }
    CHECK(closest == doctest::Approx(55.0).epsilon(1e-11));
    // An event that acts: at 100 m, b stops where it is.
    g["events"] = {{"near", {{"when", "gap.range < 100"}, {"set", {{"b.state.velocity", {0, 0, 0}}}}}}};
    Group acting = Group::from_config(g);
    REQUIRE(acting.run().finished());
    const Vec3 b = vec(acting.member("b").get_values("state.position"));
    MESSAGE("b stopped at " << b.x << ", " << b.y);
    CHECK(b.x == doctest::Approx(500.0).epsilon(1e-12));
    CHECK(b.y == doctest::Approx(-100.0).epsilon(1e-9));
    // A stop between members: |gap| = 80 m at 52.354 s.
    g.erase("events");
    g["stop"] = "gap.range < 80";
    Group stopped = Group::from_config(g);
    REQUIRE(stopped.run().finished());
    const double t80 = (1100.0 - std::sqrt(2800.0)) / 2.0 / 10.0;
    CHECK(stopped.time() == doctest::Approx(t80).epsilon(1e-11));
    CHECK(stopped.member("a").time() == stopped.time());
    CHECK(stopped.get("gap.range") == doctest::Approx(80.0).epsilon(1e-9));
}

TEST_CASE("a group's controller sees every member and assigns their stored variables") {
    json g = crossing();
    json& b = g["members"]["b"]["configuration"];
    b["setup"]["variables"] = {{"brake", {{"initial", 0}}}};
    b["setup"]["models"] = {{"brakes", {{"type", "force"}, {"frame", "ned"},
                                       {"components", {"0", "-brake * state.velocity.y", "0"}}}}};
    g["controllers"] = {{"watch", {{"callback", "watch"}, {"period", 2}}}};
    g["stop"] = "time >= 60";
    int runs = 0;
    auto callbacks = std::make_shared<Callbacks>();
    callbacks->controllers["watch"] = [&runs](ActionContext& c) {
        ++runs;
        CHECK(std::fmod(c.time(), 2.0) == 0.0);
        if (c.get("gap.range") < 200.0) {
            c.set("b.brake", 0.5);
        }
        return std::nan("");
    };
    SetupOptions options;
    options.callbacks = callbacks;
    Group group = Group::from_config(g, "", options);
    REQUIRE(group.run().finished());
    CHECK(runs == 30); // 0, 2, ..., 58
    CHECK(group.get("b.brake") == 0.5);
    // Braked, b ends well short of where it would have drifted.
    CHECK(group.get("b.geo.east") < 0.0);
}

TEST_CASE("members that step on threads of their own give the same results") {
    json g = group_of(satellite(7000e3), satellite(7100e3, {0, 0, 0}, {0, 0, 40}));
    g["members"]["c"] = {{"configuration", satellite(7200e3)}};
    g["relative"] = {{"gap", {{"from", "a"}, {"to", "c"}}}};
    g["stop"] = "time >= 200";
    g["record"] = {{"r", {{"variables", {"time", "gap.range", "b.state.position"}}, {"every", 0.5}}}};
    Group one = Group::from_config(g);
    g["threads"] = 3;
    Group three = Group::from_config(g);
    REQUIRE(one.run().finished());
    REQUIRE(three.run().finished());
    for (const char* column : {"gap.range", "b.state.position.x"}) {
        CHECK(one.results("r").column(column) == three.results("r").column(column));
    }
}

TEST_CASE("a member joins from another's release, and flies as it would alone from it") {
    const std::string dir = std::string(FLUKT_SOURCE_DIR) + "/examples/stages";
    Group group = Group::from_file(dir + "/stages.jsonc");
    REQUIRE(group.run().finished());
    double joined = -1.0;
    for (const LogEntry& e : group.events()) {
        if (e.text.find("member 'first_stage' joined") == 0) {
            joined = e.time;
        }
    }
    const json& release = group.member("launcher").releases().at(0);
    CHECK(joined == release.at("time").get<double>());
    // Alone, from the release, stepped to the group's exchanges.
    json config = parse_json(DiskFileProvider().read(dir + "/first_stage.jsonc", ""), "stage");
    config["setup"]["initial_state"] = release.at("initial_state");
    config["run"]["epoch"] = release.at("epoch");
    Simulation alone = Simulation::from_config(config, dir);
    double t = std::ceil(joined);
    while (alone.status().running()) {
        alone.advance_to(t - joined);
        t += 1.0;
    }
    const Simulation& stage = group.member("first_stage");
    CHECK(stage.time() == alone.time());
    CHECK(stage.get_values("state.position") == alone.get_values("state.position"));
    MESSAGE("the first stage joined at " << joined << " s and landed " << stage.time()
                                         << " s later");
}

TEST_CASE("a member joins when a condition holds, with start values from the group") {
    json a = satellite(7000e3);
    json c = satellite(7000e3);
    c["setup"]["variables"] = {
        {"x0", {{"initial", 0}}}, {"y0", {{"initial", 0}}}, {"vy0", {{"initial", 7500}}}};
    c["setup"]["initial_state"] = {
        {"position", {{"cartesian", {"x0", "y0", 0}}, {"frame", "inertial"}}},
        {"velocity", {{"cartesian", {0, "vy0", 0}}, {"frame", "inertial"}}}};
    json g = group_of(a, satellite(7100e3));
    g["members"]["c"] = {{"configuration", c},
                         {"joins",
                          {{"when", "time >= 30.25"},
                           {"set",
                            {{"x0", "a.state.position.x"},
                             {"y0", "a.state.position.y - 1000"},
                             {"vy0", "a.state.velocity.y"}}}}}};
    g["relative"] = {{"gap", {{"from", "a"}, {"to", "c"}}}};
    Group group = Group::from_config(g);
    CHECK(std::isnan(group.get("gap.range")));
    CHECK(std::isnan(group.get("c.geo.altitude")));
    group.advance_to(30.25);
    CHECK(group.member("c").time() == doctest::Approx(0.0).epsilon(1e-9));
    const Vec3 pa = vec(group.get_values("a.state.position"));
    const Vec3 pc = vec(group.get_values("c.state.position"));
    CHECK(pc.x == doctest::Approx(pa.x).epsilon(1e-12));
    CHECK(pc.y == doctest::Approx(pa.y - 1000).epsilon(1e-12));
    CHECK(group.get("gap.range") == doctest::Approx(1000).epsilon(1e-6));
    group.advance_to(100.0);
    CHECK(group.member("c").time() == doctest::Approx(100.0 - 30.25).epsilon(1e-12));
    CHECK(std::isfinite(group.get("gap.range")));
}

TEST_CASE("a saved group continues bit for bit as the original, after a member joined too") {
    const std::string dir = std::string(FLUKT_SOURCE_DIR) + "/examples/stages";
    const json config = parse_json(DiskFileProvider().read(dir + "/stages.jsonc", ""), "stages");
    Group original = Group::from_config(config, dir);
    original.advance_to(200.0); // the first stage joined at 138 s
    const json saved = original.save();
    // Through text, as a snapshot file would be.
    Group restored = Group::restore(config, dir, json::parse(saved.dump()));
    CHECK(restored.time() == 200.0);
    REQUIRE(original.run().finished());
    REQUIRE(restored.run().finished());
    for (const char* member : {"launcher", "first_stage"}) {
        CAPTURE(member);
        CHECK(restored.member(member).get_values("state.position") ==
              original.member(member).get_values("state.position"));
        CHECK(restored.member(member).time() == original.member(member).time());
    }
    // The same rows, NaN where the stage had not joined.
    const std::vector<double>& mine = restored.results("flight").column("apart.range");
    const std::vector<double>& theirs = original.results("flight").column("apart.range");
    REQUIRE(mine.size() == theirs.size());
    for (std::size_t i = 0; i < mine.size(); ++i) {
        CHECK((mine[i] == theirs[i] || (std::isnan(mine[i]) && std::isnan(theirs[i]))));
    }
    REQUIRE(restored.events().size() == original.events().size());
    for (std::size_t i = 0; i < original.events().size(); ++i) {
        CHECK(restored.events()[i].text == original.events()[i].text);
        CHECK(restored.events()[i].time == original.events()[i].time);
    }
    // A snapshot of another group is refused.
    json other = config;
    other["exchange"]["every"] = 2;
    CHECK_THROWS_WITH((void)Group::restore(other, dir, saved), doctest::Contains("another group"));
}

TEST_CASE("a Monte Carlo study of a group repeats on any number of threads") {
    json g = crossing();
    json& b = g["members"]["b"]["configuration"];
    b["setup"]["variables"] = {{"v", {{"initial", 10}}}};
    b["setup"]["initial_state"]["velocity"]["ned"] = {0, "v", 0};
    g["events"] = {{"closest", {{"when", "gap.range_rate > 0"}}}};
    g["stop"] = "time >= 90";
    const Group group = Group::from_config(g);
    MonteCarloSpec spec = parse_monte_carlo(json::parse(R"json({
        "runs": 12, "seed": 3,
        "dispersions": { "b.v": { "normal": { "mean": 10, "sd": 1 } } },
        "outputs": ["gap.range", "b.geo.east"], "event_outputs": ["gap.range"], "threads": 1 })json"));
    const std::vector<BatchResult> one = group.study(spec);
    spec.options.threads = 4;
    const std::vector<BatchResult> four = group.study(spec);
    REQUIRE(one.size() == 12);
    std::set<double> closest;
    for (std::size_t i = 0; i < one.size(); ++i) {
        CAPTURE(i);
        CHECK(one[i].status.finished());
        CHECK(one[i].outputs == four[i].outputs);
        CHECK(one[i].end_time == 90.0);
        // Each run's closest approach, with the range then.
        bool found = false;
        for (const LogEntry& e : one[i].events) {
            if (e.text.find("event 'closest'") == 0) {
                found = true;
                REQUIRE(e.values.size() == 1);
                closest.insert(e.values[0]);
            }
        }
        CHECK(found);
    }
    CHECK(closest.size() == 12); // each run its own speed
    // A run is the group started from its drawn values: as a group set up with them.
    const std::vector<Variant> variants = monte_carlo_variants(spec);
    const double v = variants[5].start_values.front().second;
    json fixed = g;
    fixed["members"]["b"]["configuration"]["setup"]["variables"]["v"]["initial"] = v;
    Group direct = Group::from_config(fixed);
    direct.advance_to(90.0);
    CHECK(direct.get("b.geo.east") == one[5].outputs[1]);
    // What a study cannot do.
    spec.dispersions.front().variable = "b.no_such";
    CHECK_THROWS_WITH((void)group.study(spec), doctest::Contains("no_such"));
}

TEST_CASE("a joining member's start values are \"set\", as events name them") {
    json g = group_of(satellite(7000e3), satellite(7100e3));
    g["members"]["c"] = {{"configuration", satellite(7200e3)},
                         {"joins", {{"when", "time >= 10"}, {"values", json::object()}}}};
    CHECK_THROWS_WITH_AS((void)Group::from_config(g),
                         doctest::Contains("\"set\" since Flukt 0.4.0"), ConfigError);
}
