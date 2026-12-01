#pragma once

// Plain physics functions shared by the models and by the hand-written reference simulator.

#include <flukt/math/vec3.hpp>

#include <cmath>

namespace flukt {

/// The state of an atmosphere at one point.
struct AtmosphereState {
    double density = 0.0;        ///< kg/m^3
    double pressure = 0.0;       ///< Pa
    double temperature = 0.0;    ///< K
    double speed_of_sound = 0.0; ///< m/s
};

/// Constants of the US Standard Atmosphere 1976.
inline constexpr double us1976_gas_constant = 8.31432 / 0.0289644; ///< J/(kg K), R* / M0
inline constexpr double us1976_gamma = 1.4;
inline constexpr double us1976_earth_radius = 6356766.0;       ///< m, for geopotential altitude
inline constexpr double us1976_sea_level_pressure = 101325.0;  ///< Pa
inline constexpr double us1976_sea_level_temperature = 288.15; ///< K
/// kg/m^3 (1.2250)
inline constexpr double us1976_sea_level_density =
    us1976_sea_level_pressure / (us1976_gas_constant * us1976_sea_level_temperature);

/// Equivalent airspeed: the true airspeed scaled to sea-level density, V sqrt(rho / rho0), which
/// gives the same dynamic pressure at sea level.
inline double equivalent_airspeed(double airspeed, double density) noexcept {
    return airspeed * std::sqrt(density / us1976_sea_level_density);
}

/// Impact pressure, total minus static pressure, that a pitot tube measures at a Mach number
/// and static pressure: isentropic below Mach 1, behind a normal shock (Rayleigh) above.
double impact_pressure(double mach, double pressure) noexcept;

/// Calibrated airspeed: the airspeed at which, at sea level in the standard atmosphere, a pitot
/// tube measures the same impact pressure as at this Mach number and static pressure.
double calibrated_airspeed(double mach, double pressure) noexcept;

/// The US Standard Atmosphere 1976 at a geometric altitude in metres.
///
/// Up to 86 km, the standard's layers of a fully mixed atmosphere; the temperature is the
/// kinetic temperature, which differs from the molecular-scale one between 80 and 86 km.
/// From 86 to 1000 km, the standard's model of the separate gases (N2, O, O2, Ar, He, H): their
/// number densities follow from diffusion, mixing and vertical flux, integrated once (in steps
/// of 10 m, as the standard's tables were made) and interpolated between points 100 m apart.
/// Above 1000 km, where the standard ends, density and pressure continue to fall as they do at
/// 1000 km, at 1000 K. The speed of sound is that of the standard (with 1.4 for the ratio of
/// specific heats) up to 86 km, and above it sqrt(gamma p / rho) with gamma from the mix of
/// molecules (N2, O2) and atoms (the others), rising towards 5/3.
AtmosphereState us1976(double altitude) noexcept;

/// An atmosphere off the standard, as aircraft performance uses it (ICAO, ESDU 77022): at every
/// pressure level the temperature differs from the standard's by `temperature_offset` (K), and
/// the pressure at altitude zero is `sea_level_pressure` (Pa). The pressure as a function of
/// the pressure altitude is the standard's; the geometric height of each pressure level follows
/// from the hydrostatic equation with the warmer or colder air. The offset applies in full up to
/// a pressure altitude of 71 km (geopotential) and fades out linearly by 84.852 km; above, the
/// standard's upper atmosphere is shifted up or down by the height the offset and the sea-level
/// pressure gave the column below. With no offset and 101325 Pa this is us1976(altitude).
AtmosphereState us1976(double altitude, double temperature_offset,
                       double sea_level_pressure) noexcept;

/// The pressure altitude (geopotential, m) at which the US Standard Atmosphere 1976 has the
/// given pressure, below 84.852 km.
double us1976_pressure_altitude(double pressure) noexcept;

/// Point-mass gravity: the acceleration at position r from a body with gravitational
/// parameter mu at the origin.
inline Vec3 gravity_point_mass(const Vec3& r, double mu) noexcept {
    const double r2 = norm2(r);
    const double rn = std::sqrt(r2);
    return r * (-mu / (r2 * rn));
}

/// Gravity with the J2 term, in a frame centred on the body with z along its figure axis.
Vec3 gravity_j2(const Vec3& r, double mu, double j2, double radius) noexcept;

/// Gravity with the J2 term in any frame centred on the body; `pole` is the unit vector along
/// the body's figure axis (the z axis of its body-fixed frame).
Vec3 gravity_j2(const Vec3& r, double mu, double j2, double radius, const Vec3& pole) noexcept;

} // namespace flukt
