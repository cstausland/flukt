#pragma once

// Data of the bodies of the solar system: gravitational parameters, shapes and IAU rotation
// models. Generated from NAIF's planetary constants kernels (third_party/naif).

#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// An IAU rotation model (Archinal et al. 2018, as in NAIF's pck00011.tpc). With T in Julian
/// centuries and d in days of TDB since J2000.0, and the phase angles theta_i = a_i + b_i T +
/// c_i T^2 (degrees):
///   right ascension of the pole  ra  = ra[0] + ra[1] T + ra[2] T^2 + sum ra_i sin(theta_i)
///   declination of the pole      dec = dec[0] + dec[1] T + dec[2] T^2 + sum dec_i cos(theta_i)
///   prime meridian               W   = pm[0] + pm[1] d + pm[2] d^2 + sum pm_i sin(theta_i)
/// all in degrees, relative to the ICRF.
struct IauRotation {
    std::array<double, 3> ra{}, dec{}, pm{};
    std::vector<double> ra_terms, dec_terms, pm_terms;
    std::vector<std::array<double, 3>> phases; ///< a_i, b_i, c_i per phase angle.
};

/// A body of the solar system.
struct BodyData {
    std::string_view name;
    int naif_id = 0;
    double gm = 0.0;        ///< m^3/s^2, of the body itself.
    double gm_system = 0.0; ///< m^3/s^2, with its satellites: for its pull on distant bodies.
    std::array<double, 3> radii{}; ///< m: two equatorial radii and the polar radius.
    IauRotation rotation;
};

/// The data of a body by name ("sun", "mercury", "venus", "earth", "moon", "mars", "jupiter",
/// "saturn", "uranus", "neptune"), or null.
const BodyData* find_body(std::string_view name) noexcept;

/// The names of all bodies with data.
std::vector<std::string> body_names();

/// The source of the data, for documentation and outputs.
std::string_view body_data_source() noexcept;

} // namespace flukt
