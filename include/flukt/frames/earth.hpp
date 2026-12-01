#pragma once

#include <flukt/math/mat3.hpp>
#include <flukt/math/vec3.hpp>

#include <numbers>

namespace flukt {

/// A reference ellipsoid: equatorial radius and flattening.
struct Ellipsoid {
    double a = 6378137.0;
    double f = 1.0 / 298.257223563;

    constexpr double b() const noexcept { return a * (1.0 - f); }
    constexpr double e2() const noexcept { return f * (2.0 - f); }
};

/// WGS84 and Earth constants.
inline constexpr Ellipsoid wgs84{6378137.0, 1.0 / 298.257223563};
inline constexpr double earth_mu = 3.986004418e14; ///< m^3/s^2, WGS84
/// rad/s: the rate of the Earth rotation angle per second of UT1 (IERS Conventions 2010).
/// WGS84 rounds it to 7.292115e-5.
inline constexpr double earth_rotation_rate =
    2.0 * std::numbers::pi * 1.00273781191135448 / 86400.0;
inline constexpr double earth_j2 = 1.08262982131e-3; ///< from WGS84/EGM2008 C20
inline constexpr double standard_gravity = 9.80665;  ///< m/s^2

/// Geodetic coordinates: latitude and longitude in radians, height above the ellipsoid in m.
struct Geodetic {
    double latitude = 0.0;
    double longitude = 0.0;
    double altitude = 0.0;
};

/// Body-fixed Cartesian position of geodetic coordinates.
Vec3 geodetic_to_fixed(const Geodetic& g, const Ellipsoid& e = wgs84) noexcept;

/// Geodetic coordinates of a body-fixed Cartesian position, accurate to well below a
/// millimetre from the centre of the Earth to beyond the Moon.
Geodetic fixed_to_geodetic(const Vec3& r, const Ellipsoid& e = wgs84) noexcept;

/// c_fixed_ned: maps local north-east-down components at the given geodetic latitude and
/// longitude to body-fixed components. Its columns are the north, east and down directions.
Mat3 c_fixed_ned(double latitude, double longitude) noexcept;

/// The Earth rotation angle (IAU 2000) in radians, in [0, 2 pi), for a UT1 date given as a
/// two-part Julian date.
double earth_rotation_angle(double jd1, double jd2) noexcept;

} // namespace flukt
