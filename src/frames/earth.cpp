#include <flukt/frames/earth.hpp>

#include <cmath>
#include <numbers>

namespace flukt {

Vec3 geodetic_to_fixed(const Geodetic& g, const Ellipsoid& e) noexcept {
    const double sl = std::sin(g.latitude), cl = std::cos(g.latitude);
    const double n = e.a / std::sqrt(1.0 - e.e2() * sl * sl);
    return {(n + g.altitude) * cl * std::cos(g.longitude),
            (n + g.altitude) * cl * std::sin(g.longitude), (n * (1.0 - e.e2()) + g.altitude) * sl};
}

Geodetic fixed_to_geodetic(const Vec3& r, const Ellipsoid& e) noexcept {
    // Bowring's method, iterated: start from the parametric latitude and refine. Two to three
    // iterations reach rounding level for any point outside a few km of the centre.
    const double a = e.a;
    const double b = e.b();
    const double e2 = e.e2();
    const double ep2 = e2 / (1.0 - e2);
    const double p = std::hypot(r.x, r.y);
    Geodetic g;
    g.longitude = std::atan2(r.y, r.x);
    if (p < 1e-9 * a) {
        // On the polar axis.
        g.latitude = r.z >= 0.0 ? std::numbers::pi / 2 : -std::numbers::pi / 2;
        g.altitude = std::abs(r.z) - b;
        return g;
    }
    double beta = std::atan2(a * r.z, b * p); // parametric latitude
    double lat = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double sb = std::sin(beta), cb = std::cos(beta);
        lat = std::atan2(r.z + ep2 * b * sb * sb * sb, p - e2 * a * cb * cb * cb);
        const double new_beta = std::atan2((1.0 - e.f) * std::sin(lat), std::cos(lat));
        if (std::abs(new_beta - beta) < 1e-15) {
            beta = new_beta;
            break;
        }
        beta = new_beta;
    }
    g.latitude = lat;
    const double sl = std::sin(lat), cl = std::cos(lat);
    const double n = a / std::sqrt(1.0 - e2 * sl * sl);
    // This form is well conditioned at all latitudes.
    g.altitude = p * cl + r.z * sl - a * a / n;
    return g;
}

Mat3 c_fixed_ned(double latitude, double longitude) noexcept {
    const double sl = std::sin(latitude), cl = std::cos(latitude);
    const double so = std::sin(longitude), co = std::cos(longitude);
    const Vec3 north{-sl * co, -sl * so, cl};
    const Vec3 east{-so, co, 0.0};
    const Vec3 down{-cl * co, -cl * so, -sl};
    return Mat3::from_columns(north, east, down);
}

double earth_rotation_angle(double jd1, double jd2) noexcept {
    // IAU 2000 Earth rotation angle, as in ERFA's eraEra00.
    constexpr double two_pi = 2.0 * std::numbers::pi;
    double d1, d2;
    if (jd1 < jd2) {
        d1 = jd1;
        d2 = jd2;
    } else {
        d1 = jd2;
        d2 = jd1;
    }
    const double t = d1 + (d2 - 2451545.0);
    const double f = std::fmod(d1, 1.0) + std::fmod(d2, 1.0);
    double theta = two_pi * (f + 0.7790572732640 + 0.00273781191135448 * t);
    theta = std::fmod(theta, two_pi);
    if (theta < 0.0) {
        theta += two_pi;
    }
    return theta;
}

} // namespace flukt
