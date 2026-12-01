#include <flukt/math/mat3.hpp>
#include <flukt/math/roots.hpp>
#include <flukt/math/vec3.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>

using namespace flukt;

TEST_CASE("vector arithmetic") {
    const Vec3 a{1, 2, 3}, b{-4, 5, 0.5};
    CHECK(a + b == Vec3{-3, 7, 3.5});
    CHECK(a - b == Vec3{5, -3, 2.5});
    CHECK(2.0 * a == Vec3{2, 4, 6});
    CHECK(dot(a, b) == doctest::Approx(-4 + 10 + 1.5));
    CHECK(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}) == Vec3{0, 0, 1});
    CHECK(norm(Vec3{3, 4, 0}) == doctest::Approx(5.0));
    CHECK(normalized(Vec3{0, 0, 0}, Vec3{1, 0, 0}) == Vec3{1, 0, 0});
    double raw[3];
    a.store(raw);
    CHECK(Vec3::load(raw) == a);
}

TEST_CASE("matrix arithmetic") {
    const Mat3 a{1, 2, 3, 4, 5, 6, 7, 8, 10};
    const Vec3 v{1, -1, 2};
    CHECK(a * v == Vec3{5, 11, 19});
    CHECK(transpose_times(a, v) == transpose(a) * v);
    CHECK(determinant(a) == doctest::Approx(-3.0));
    const Mat3 i = Mat3::identity();
    CHECK((a * i).m == a.m);
    CHECK(Mat3::from_columns(a.column(0), a.column(1), a.column(2)).m == a.m);
    CHECK(Mat3::from_rows(a.row(0), a.row(1), a.row(2)).m == a.m);
    double raw[9];
    a.store(raw);
    CHECK(Mat3::load(raw).m == a.m);
}

TEST_CASE("locate_crossing finds a smooth root on the true side") {
    auto g = [](double t) {
        return std::sin(t);
    }; // crosses 0 at pi, falling
    // Condition "-sin(t) >= 0" becomes true at pi.
    auto h = [&](double t) {
        return -g(t);
    };
    int calls = 0;
    auto counted = [&](double t) {
        ++calls;
        return h(t);
    };
    const double t = locate_crossing(counted, 2.0, h(2.0), 4.0, h(4.0), false, 1e-12);
    CHECK(h(t) >= 0.0);
    CHECK(std::abs(t - std::numbers::pi) < 1e-12);
    CHECK(calls < 20);
}

TEST_CASE("locate_crossing with a strict condition and an exact zero") {
    // g(t) = t - 1 on [0, 2]; strict: true only for t > 1.
    auto g = [](double t) {
        return t - 1.0;
    };
    const double t = locate_crossing(g, 0.0, -1.0, 2.0, 1.0, true, 1e-10);
    CHECK(g(t) > 0.0);
    CHECK(t - 1.0 < 1e-9);
}

TEST_CASE("locate_crossing handles a steep, nearly discontinuous function") {
    auto g = [](double t) {
        return std::tanh(1e6 * (t - 0.3));
    };
    const double t = locate_crossing(g, 0.0, g(0.0), 1.0, g(1.0), false, 1e-12);
    CHECK(g(t) >= 0.0);
    CHECK(std::abs(t - 0.3) < 1e-9);
}

TEST_CASE("locate_switch bisects a true/false condition") {
    auto p = [](double t) {
        return t * t > 2.0;
    };
    const double t = locate_switch(p, 0.0, 2.0, 1e-12);
    CHECK(p(t));
    CHECK(std::abs(t - std::sqrt(2.0)) < 1e-11);
}
