#pragma once

// The Earth's main magnetic field from spherical-harmonic models: IGRF-14 (IAGA) and WMM2025
// (NOAA/NGA).

#include <flukt/math/vec3.hpp>

#include <string_view>

namespace flukt {

enum class GeomagModel {
    igrf14, ///< International Geomagnetic Reference Field, 14th generation: 1900 to 2030.
    wmm2025 ///< World Magnetic Model 2025: 2025 to 2030.
};

/// The model's name, such as "IGRF-14".
std::string_view geomag_name(GeomagModel model) noexcept;
/// The years the model is valid for, as decimal years.
double geomag_valid_from(GeomagModel model) noexcept;
double geomag_valid_to(GeomagModel model) noexcept;

/// The main field (T) at a point given in the Earth-fixed frame (m), at a decimal year, in
/// Earth-fixed components. Between IGRF's epochs the coefficients are interpolated linearly;
/// after the last epoch they follow the secular variation, as the models define.
Vec3 geomagnetic_field(GeomagModel model, double year, const Vec3& fixed) noexcept;

/// The decimal year of a UTC date: the year plus the fraction of it that has passed, with
/// day_of_year 1 at the start of 1 January (time.day_of_year), as the WMM defines it.
double decimal_year(int year, double day_of_year) noexcept;

} // namespace flukt
