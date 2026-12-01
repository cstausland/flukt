// Earth geometry, time and the standard atmosphere against published values.

#include <flukt/frames/earth.hpp>
#include <flukt/models/physics.hpp>
#include <flukt/time/time.hpp>

#include <doctest/doctest.h>

#include <cmath>
#include <numbers>

using namespace flukt;

TEST_CASE("geodetic coordinates of known points") {
    const Vec3 equator = geodetic_to_fixed({0, 0, 0});
    CHECK(equator.x == doctest::Approx(6378137.0));
    CHECK(std::abs(equator.y) < 1e-9);
    CHECK(std::abs(equator.z) < 1e-9);
    const Vec3 pole = geodetic_to_fixed({std::numbers::pi / 2, 0, 0});
    CHECK(pole.z == doctest::Approx(6356752.314245).epsilon(1e-12));
    const Geodetic p = fixed_to_geodetic({0, 0, 6356752.314245 + 1000});
    CHECK(p.latitude == doctest::Approx(std::numbers::pi / 2));
    CHECK(p.altitude == doctest::Approx(1000).epsilon(1e-9));
}

TEST_CASE("geodetic conversion round trips from below the surface to beyond geostationary orbit") {
    double worst_h = 0.0, worst_lat = 0.0;
    for (double lat = -1.5707963; lat <= 1.5707963; lat += 0.137) {
        for (double h : {-5000.0, 0.0, 10.0, 86000.0, 400e3, 36e6, 400e6}) {
            const Geodetic g{lat, 2.1, h};
            const Geodetic back = fixed_to_geodetic(geodetic_to_fixed(g));
            worst_h = std::max(worst_h, std::abs(back.altitude - h));
            worst_lat = std::max(worst_lat, std::abs(back.latitude - lat));
            CHECK(back.longitude == doctest::Approx(2.1).epsilon(1e-14));
        }
    }
    CHECK(worst_h < 1e-6);
    CHECK(worst_lat < 1e-13);
}

TEST_CASE("local north-east-down axes") {
    const Mat3 c = c_fixed_ned(0.0, 0.0);
    CHECK(c.column(0) == Vec3{0, 0, 1}); // north
    CHECK(c.column(1) == Vec3{0, 1, 0}); // east
    CHECK(c.column(2).x == -1.0);        // down, towards the centre
    const Mat3 d = c_fixed_ned(0.7, -2.0);
    CHECK(determinant(d) == doctest::Approx(1.0));
    const Mat3 i = transpose(d) * d;
    CHECK(i(0, 1) == doctest::Approx(0.0).scale(1));
    CHECK(i(2, 2) == doctest::Approx(1.0));
}

TEST_CASE("epochs and the Earth rotation angle") {
    auto d = parse_date("2000-01-01T12:00:00Z");
    REQUIRE(d);
    CHECK(d->date.day + d->date.fraction == 2451545.0);
    d = parse_date("2027-06-01T06:30:15.5Z");
    REQUIRE(d);
    CHECK(d->date.fraction ==
          doctest::Approx((6 + 30 / 60.0 + 15.5 / 3600.0) / 24.0).epsilon(1e-15));
    CHECK_FALSE(parse_date("2027-06-01 06:30"));
    CHECK_FALSE(parse_date("2027-13-01T00:00:00Z"));
    CHECK_FALSE(parse_date("2027-06-01T00:00:00"));
    // The value ERFA's own test suite expects for eraEra00(2400000.5, 54388.0).
    CHECK(std::abs(earth_rotation_angle(2400000.5, 54388.0) - 0.4022837240028158102) < 1e-12);
}

TEST_CASE("US Standard Atmosphere 1976 matches the published table") {
    struct Row {
        double h, t, p, rho;
    };
    // Geometric altitude (m), temperature (K), pressure (Pa), density (kg/m^3), from the
    // published tables of the standard (NOAA/NASA/USAF, 1976).
    const Row rows[] = {
        {0, 288.150, 1.01325e5, 1.2250},       {5000, 255.676, 5.4048e4, 7.3643e-1},
        {10000, 223.252, 2.6500e4, 4.1351e-1}, {15000, 216.650, 1.2111e4, 1.9476e-1},
        {20000, 216.650, 5.5293e3, 8.8910e-2}, {30000, 226.509, 1.1970e3, 1.8410e-2},
        {40000, 250.350, 2.8714e2, 3.9957e-3}, {50000, 270.650, 7.9779e1, 1.0269e-3},
        {60000, 247.021, 2.1959e1, 3.0968e-4}, {70000, 219.585, 5.2209e0, 8.2829e-5},
    };
    for (const Row& r : rows) {
        CAPTURE(r.h);
        const AtmosphereState s = us1976(r.h);
        CHECK(s.temperature == doctest::Approx(r.t).epsilon(2e-5));
        CHECK(s.pressure == doctest::Approx(r.p).epsilon(1e-4));
        CHECK(s.density == doctest::Approx(r.rho).epsilon(1e-4));
    }
    CHECK(us1976(0).speed_of_sound == doctest::Approx(340.294).epsilon(1e-6));
}

TEST_CASE("US Standard Atmosphere 1976 above 86 km matches the published table") {
    struct Row {
        double km, p, rho;
    };
    // Pressure and density over their sea-level values, from the standard's tables (as listed
    // in the Public Domain Aeronautical Software program atmos76).
    const Row rows[] = {
        {86, 3.6850e-6, 5.680e-6},    {93, 1.0660e-6, 1.632e-6},    {100, 3.1593e-7, 4.575e-7},
        {107, 1.0611e-7, 1.341e-7},   {114, 4.3892e-8, 4.061e-8},   {121, 2.3095e-8, 1.614e-8},
        {128, 1.3997e-8, 7.932e-9},   {135, 9.2345e-9, 4.461e-9},   {142, 6.4440e-9, 2.741e-9},
        {150, 4.4828e-9, 1.694e-9},   {160, 2.9997e-9, 1.007e-9},   {170, 2.0933e-9, 6.380e-10},
        {180, 1.5072e-9, 4.240e-10},  {190, 1.1118e-9, 2.923e-10},  {200, 8.3628e-10, 2.074e-10},
        {220, 4.9494e-10, 1.116e-10}, {260, 1.9634e-10, 3.871e-11}, {300, 8.6557e-11, 1.564e-11},
        {400, 1.4328e-11, 2.288e-12}, {500, 2.9840e-12, 4.257e-13}, {600, 8.1056e-13, 9.279e-14},
        {700, 3.1491e-13, 2.506e-14}, {800, 1.6813e-13, 9.272e-15}, {900, 1.0731e-13, 4.701e-15},
        {1000, 7.4155e-14, 2.907e-15},
    };
    for (const Row& r : rows) {
        CAPTURE(r.km);
        const AtmosphereState s = us1976(r.km * 1000.0);
        // The tables have four or five digits; the integration differs from the one that made
        // them by up to 4e-4.
        CHECK(s.pressure == doctest::Approx(r.p * us1976_sea_level_pressure).epsilon(5e-4));
        CHECK(s.density == doctest::Approx(r.rho * us1976_sea_level_density).epsilon(5e-4));
    }
    // Kinetic temperatures from the standard's Table I.
    CHECK(us1976(86000).temperature == doctest::Approx(186.867).epsilon(2e-5));
    CHECK(us1976(100000).temperature == doctest::Approx(195.08).epsilon(5e-5));
    CHECK(us1976(150000).temperature == doctest::Approx(634.39).epsilon(5e-5));
    CHECK(us1976(500000).temperature == doctest::Approx(999.24).epsilon(5e-5));
    // Continuous across 86 km and at the corners between stretches of the temperature.
    for (const double z : {86000.0, 91000.0, 110000.0, 120000.0}) {
        CAPTURE(z);
        CHECK(us1976(z + 1e-3).density == doctest::Approx(us1976(z - 1e-3).density).epsilon(2e-4));
        CHECK(us1976(z + 1e-3).pressure ==
              doctest::Approx(us1976(z - 1e-3).pressure).epsilon(2e-4));
        CHECK(us1976(z + 1e-3).temperature ==
              doctest::Approx(us1976(z - 1e-3).temperature).epsilon(1e-6));
    }
    // The speed of sound: the standard's below 86 km, from the composition above.
    const AtmosphereState below = us1976(86000 - 1e-3), above = us1976(86000 + 1e-3);
    CHECK(above.speed_of_sound == doctest::Approx(below.speed_of_sound).epsilon(1e-3));
    for (const double z : {300000.0, 500000.0, 1000000.0}) {
        CAPTURE(z);
        const AtmosphereState s = us1976(z);
        const double gamma = s.speed_of_sound * s.speed_of_sound * s.density / s.pressure;
        CHECK(gamma > 1.55);
        CHECK(gamma < 5.0 / 3.0);
    }
    // Beyond 1000 km: continuing to fall smoothly.
    CHECK(us1976(1000000.0 + 1e-3).density ==
          doctest::Approx(us1976(1000000.0 - 1e-3).density).epsilon(1e-6));
    CHECK(us1976(1200000).density < us1976(1100000).density);
    CHECK(us1976(1200000).density > 0.0);
}

TEST_CASE("J2 gravity reduces to point-mass gravity on the axis scaled as expected") {
    const Vec3 r{7e6, 0, 0};
    const Vec3 pm = gravity_point_mass(r, earth_mu);
    const Vec3 j2 = gravity_j2(r, earth_mu, earth_j2, wgs84.a);
    // In the equatorial plane J2 strengthens gravity by 1.5 J2 (R/r)^2.
    const double k = 1.5 * earth_j2 * std::pow(wgs84.a / 7e6, 2);
    CHECK(j2.x == doctest::Approx(pm.x * (1 + k)).epsilon(1e-14));
    CHECK(gravity_j2({0, 0, 7e6}, earth_mu, 0.0, wgs84.a).z == doctest::Approx(-earth_mu / 49e12));
}
