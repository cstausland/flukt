#include <flukt/core/definition.hpp>
#include <flukt/core/error.hpp>
#include <flukt/math/table.hpp>

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

using namespace flukt;

namespace {

double lookup1(const Table& t, double x, bool* outside_out = nullptr) {
    int cache[1] = {0};
    bool outside = false;
    const double v = t.lookup({&x, 1}, cache, outside);
    if (outside_out) {
        *outside_out = outside;
    }
    return v;
}

} // namespace

TEST_CASE("one-dimensional interpolation, edges and out-of-range modes") {
    const std::vector<std::vector<double>> axes{{0.0, 1.0, 3.0}};
    const std::vector<double> values{10.0, 20.0, 0.0};

    const Table err(axes, values, {OutOfRange::error});
    CHECK(lookup1(err, 0.0) == 10.0);
    CHECK(lookup1(err, 0.5) == doctest::Approx(15.0));
    CHECK(lookup1(err, 2.0) == doctest::Approx(10.0));
    CHECK(lookup1(err, 3.0) == 0.0);
    bool outside = false;
    CHECK(lookup1(err, 4.0, &outside) == 0.0); // clamped
    CHECK(outside);
    outside = false;
    lookup1(err, 2.9, &outside);
    CHECK_FALSE(outside);
    const double x = 4.0;
    CHECK(err.first_outside({&x, 1}) == 0);

    const Table clamp(axes, values, {OutOfRange::clamp});
    CHECK(lookup1(clamp, -1.0, &outside) == 10.0);
    CHECK_FALSE(outside);

    const Table linear(axes, values, {OutOfRange::linear});
    CHECK(lookup1(linear, -1.0) == doctest::Approx(0.0));
    CHECK(lookup1(linear, 4.0) == doctest::Approx(-10.0));
    CHECK(linear.first_outside({&x, 1}) == -1);
}

TEST_CASE("the interval cache gives the same results as a fresh search") {
    std::vector<double> axis, values;
    for (int i = 0; i <= 50; ++i) {
        axis.push_back(i * 0.1 + 0.001 * i * i);
        values.push_back(std::sin(i * 0.3));
    }
    const Table t({axis}, values, {OutOfRange::clamp});
    int cache[1] = {0};
    for (double x : {0.05, 0.2, 0.21, 0.3, 4.0, 0.0, 7.0, 3.3, 3.31, 3.29, -1.0, 2.0}) {
        bool o = false;
        int fresh[1] = {0};
        CHECK(t.lookup({&x, 1}, cache, o) == t.lookup({&x, 1}, fresh, o));
    }
}

TEST_CASE("two- and three-dimensional interpolation is exact for multilinear data") {
    // f(x, y) = 1 + 2x + 3y + 4xy is reproduced exactly by bilinear interpolation.
    auto f2 = [](double x, double y) {
        return 1 + 2 * x + 3 * y + 4 * x * y;
    };
    const std::vector<double> ax{0, 1, 2.5}, ay{-1, 0, 2, 3};
    std::vector<double> v2;
    for (double x : ax) {
        for (double y : ay) {
            v2.push_back(f2(x, y));
        }
    }
    const Table t2({ax, ay}, v2, {OutOfRange::error, OutOfRange::error});
    int cache2[2] = {0, 0};
    for (double x : {0.0, 0.3, 1.7, 2.5}) {
        for (double y : {-1.0, -0.2, 1.1, 2.9}) {
            const double in[2] = {x, y};
            bool o = false;
            CHECK(t2.lookup(in, cache2, o) == doctest::Approx(f2(x, y)).epsilon(1e-14));
            CHECK_FALSE(o);
        }
    }

    auto f3 = [](double x, double y, double z) {
        return x - 2 * y + 0.5 * z + x * y * z;
    };
    const std::vector<double> az{0, 1, 4};
    std::vector<double> v3;
    for (double x : ax) {
        for (double y : ay) {
            for (double z : az) {
                v3.push_back(f3(x, y, z));
            }
        }
    }
    const Table t3({ax, ay, az}, v3, {OutOfRange::error, OutOfRange::error, OutOfRange::error});
    int cache3[3] = {0, 0, 0};
    const double in[3] = {1.3, 0.4, 2.2};
    bool o = false;
    CHECK(t3.lookup(in, cache3, o) == doctest::Approx(f3(1.3, 0.4, 2.2)).epsilon(1e-14));
}

TEST_CASE("invalid tables are rejected with an explanation") {
    CHECK_THROWS_AS((void)Table({{0, 1}}, {1.0}, {OutOfRange::error}), std::invalid_argument);
    CHECK_THROWS_AS((void)Table({{0, 0}}, {1.0, 2.0}, {OutOfRange::error}), std::invalid_argument);
    CHECK_THROWS_AS((void)Table({{1}}, {1.0}, {OutOfRange::error}), std::invalid_argument);
    CHECK_THROWS_WITH((void)Table({{0, 2, 1}}, {1, 2, 3}, {OutOfRange::error}),
                      doctest::Contains("strictly increasing"));
}

TEST_CASE("CSV tables with one input, a header line and comments") {
    std::vector<std::vector<double>> axes;
    std::vector<double> values;
    parse_csv_table("# drag coefficient\nmach,cd\n0, 0.30\n0.8,0.32\n1.2;0.55\n\n3.0\t0.40\n", 1,
                    axes, values, "test");
    CHECK(axes[0] == std::vector<double>{0, 0.8, 1.2, 3.0});
    CHECK(values == std::vector<double>{0.30, 0.32, 0.55, 0.40});

    parse_csv_table("0 1\n1 2\n", 1, axes, values, "test");
    CHECK(values == std::vector<double>{1, 2});

    CHECK_THROWS_WITH((void)parse_csv_table("0,1\n1,x\n", 1, axes, values, "t"),
                      doctest::Contains("line 2"));
}

TEST_CASE("CSV tables with two inputs") {
    std::vector<std::vector<double>> axes;
    std::vector<double> values;
    parse_csv_table("mach\\alpha, 0, 0.1\n0.5, 1, 2\n1.5, 3, 4\n2.5, 5, 6,\n", 2, axes, values,
                    "t");
    CHECK(axes[0] == std::vector<double>{0.5, 1.5, 2.5});
    CHECK(axes[1] == std::vector<double>{0, 0.1});
    CHECK(values == std::vector<double>{1, 2, 3, 4, 5, 6});
}

TEST_CASE("table definitions: inline data, modes and scale factors") {
    const json def = json::parse(R"({
        "table": { "axes": [[0, 90]], "values": [1, 3] },
        "inputs": ["alpha"],
        "out_of_range": "linear",
        "input_scale": 0.017453292519943295,
        "value_scale": 2
    })");
    const ScalarDefinition d = parse_scalar_definition(def, "here", {});
    REQUIRE(d.kind == ScalarDefinition::Kind::table);
    CHECK(d.inputs == std::vector<std::string>{"alpha"});
    CHECK(d.table->axis(0)[1] == doctest::Approx(std::numbers::pi / 2));
    CHECK(d.table->values()[1] == 6.0);
    CHECK(d.table->mode(0) == OutOfRange::linear);
}

TEST_CASE("table definitions report mistakes clearly") {
    CHECK_THROWS_WITH(
        (void)parse_scalar_definition(json::parse(R"({"table": {"axes": [[0,1]], "values": [1,2]}})"),
                                "setup.models.drag.cd", {}),
        doctest::Contains("needs \"inputs\""));
    CHECK_THROWS_WITH(
        (void)parse_scalar_definition(json::parse(R"({"table": {"axes": [[0,1]], "values": [1,2]},
                                                                "inputs": ["a"], "out_of_rang": "clamp"})"),
                                "x", {}),
        doctest::Contains("Did you mean 'out_of_range'?"));
    CHECK_THROWS_WITH(
        (void)parse_scalar_definition(json::parse(R"({"table": {"axes": [[0,1]], "values": [1,2]},
                                                                "inputs": ["a", "b"]})"),
                                "x", {}),
        doctest::Contains("1 axis but 2 inputs"));
    CHECK_THROWS_WITH(
        (void)parse_scalar_definition(json::parse(R"({"table": "cd.csv", "inputs": ["a"]})"), "x", {}),
        doctest::Contains("no files can be read"));
    CHECK_THROWS_WITH((void)parse_scalar_definition(json::parse("true"), "x", {}),
                      doctest::Contains("expected a number, a value with a unit"));
}

TEST_CASE("the gradient of a table, inside, at its ends and beyond them") {
    // Three inputs on uneven axes, against central differences.
    const std::vector<std::vector<double>> axes{{0.0, 1.0, 3.0}, {-1.0, 2.0}, {0.0, 0.5, 1.0}};
    std::vector<double> values;
    for (double x : axes[0]) {
        for (double y : axes[1]) {
            for (double z : axes[2]) {
                values.push_back(x * x - 2 * x * y + y * z + 3 * z * z);
            }
        }
    }
    for (const OutOfRange mode : {OutOfRange::clamp, OutOfRange::linear}) {
        const Table t(axes, values, {mode, mode, mode});
        for (const std::array<double, 3> x : {std::array<double, 3>{0.3, 0.1, 0.7},
                                              std::array<double, 3>{2.2, 1.9, 0.2},
                                              std::array<double, 3>{3.5, -1.4, 0.4}}) {
            CAPTURE(x[0]);
            int cache[3] = {0, 0, 0};
            bool outside = false;
            double gradient[3];
            const double v = t.interpolate_gradient(
                x, cache, outside, [&](std::size_t i) { return values[i]; }, gradient);
            CHECK(v == doctest::Approx(t.lookup(x, cache, outside)));
            for (int d = 0; d < 3; ++d) {
                const double h = 1e-7;
                std::array<double, 3> hi = x, lo = x;
                hi[static_cast<std::size_t>(d)] += h;
                lo[static_cast<std::size_t>(d)] -= h;
                const double slope =
                    (t.lookup(hi, cache, outside) - t.lookup(lo, cache, outside)) /
                    (2 * h);
                CHECK(gradient[d] == doctest::Approx(slope).epsilon(1e-6));
            }
        }
    }
}
