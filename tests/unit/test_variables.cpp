#include <flukt/core/error.hpp>
#include <flukt/core/variables.hpp>

#include <doctest/doctest.h>

using namespace flukt;

TEST_CASE("variables get consecutive offsets and resolve by name and component") {
    VariableTable vars;
    const int t = vars.add("time", Shape::scalar, Origin::stored, "s");
    const int v = vars.add("state.velocity", Shape::vec3, Origin::stored, "m/s");
    const int q = vars.add("state.attitude", Shape::quat, Origin::stored);
    const int c = vars.add("frame.c_int_ned", Shape::mat3, Origin::computed);
    CHECK(vars[t].offset == 0);
    CHECK(vars[v].offset == 1);
    CHECK(vars[q].offset == 4);
    CHECK(vars[c].offset == 8);
    CHECK(vars.value_count() == 17);

    const VarRef vz = vars.resolve("state.velocity.z", "");
    CHECK(vz.variable == v);
    CHECK(vz.offset == 3);
    CHECK(vz.size == 1);
    CHECK(vars.name_of(vz) == "state.velocity.z");

    CHECK(vars.resolve("state.attitude.w", "").offset == 4);
    CHECK(vars.resolve("frame.c_int_ned.yz", "").offset == 8 + 5);
    CHECK(vars.resolve("state.velocity", "").size == 3);
    CHECK(vars.name_of_slot(2) == "state.velocity.y");
    CHECK(vars.name_of_slot(0) == "time");
}

TEST_CASE("unknown names give a suggestion") {
    VariableTable vars;
    vars.add("aero.mach", Shape::scalar, Origin::computed);
    vars.add("state.velocity", Shape::vec3, Origin::stored);
    CHECK_THROWS_WITH(
        (void)vars.resolve("aero.mahc", "setup.variables.cd"),
        doctest::Contains(
            "setup.variables.cd: unknown variable 'aero.mahc'. Did you mean 'aero.mach'?"));
    CHECK_THROWS_WITH((void)vars.resolve("state.velocity.w", ""),
                      doctest::Contains("components are x, y, z"));
    CHECK_THROWS_WITH((void)vars.resolve("aero.mach.x", ""), doctest::Contains("has no components"));
    CHECK_FALSE(vars.try_resolve("nothing").has_value());
}

TEST_CASE("invalid, reserved and conflicting names are rejected") {
    VariableTable vars;
    CHECK_THROWS_AS((void)vars.add("1abc", Shape::scalar, Origin::defined), ConfigError);
    CHECK_THROWS_AS((void)vars.add("a..b", Shape::scalar, Origin::defined), ConfigError);
    CHECK_THROWS_AS((void)vars.add("a-b", Shape::scalar, Origin::defined), ConfigError);
    CHECK_THROWS_WITH((void)vars.add("pi", Shape::scalar, Origin::defined),
                      doctest::Contains("expressions use it"));
    vars.add("wind", Shape::vec3, Origin::computed);
    CHECK_THROWS_WITH((void)vars.add("wind", Shape::scalar, Origin::defined),
                      doctest::Contains("already"));
    CHECK_THROWS_WITH((void)vars.add("wind.x", Shape::scalar, Origin::defined),
                      doctest::Contains("component of 'wind'"));
    vars.add("gust.y", Shape::scalar, Origin::defined);
    CHECK_THROWS_WITH((void)vars.add("gust", Shape::vec3, Origin::defined),
                      doctest::Contains("'gust.y' already exists"));
    // A dotted name that is not a component is fine.
    vars.add("wind.speed", Shape::scalar, Origin::computed);
    CHECK(vars.find("wind.speed") >= 0);
    CHECK(vars.add("Cd_scale", Shape::scalar, Origin::defined) >= 0);
}
