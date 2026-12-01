#pragma once

// Atmospheric turbulence as MIL-F-8785C defines it: the Dryden and von Karman spectra, and the
// intensities and scale lengths of its low- and high-altitude models. The model types
// "turbulence" and "discrete_gust" use them (docs/turbulence.md).

#include <array>

namespace flukt::turbulence {

/// The form of the spectra.
enum class Form { dryden, von_karman };

/// The constant of the von Karman spectra, which MIL-F-8785C rounds to 1.339:
/// Gamma(1/3) / (sqrt(pi) Gamma(5/6)), so that each spectrum integrates to sigma^2.
inline constexpr double von_karman_a = 1.3389852790652803;

/// One-sided spectra of the turbulence velocity along the flight path (u) and across it (v and
/// w), per unit of spatial frequency Omega (rad/m), in m^2/s^2 per rad/m. Each integrates over
/// 0 < Omega < infinity to sigma^2. `length` is the scale length in metres.
double longitudinal_spectrum(Form form, double sigma, double length, double omega) noexcept;
double transverse_spectrum(Form form, double sigma, double length, double omega) noexcept;

/// The one-sided spectrum of the rolling gust p (the spanwise gradient of the vertical gust),
/// in rad^2/s^2 per rad/m, for a vehicle of the given span; the same for both forms.
double roll_spectrum(double sigma_w, double length_w, double span, double omega) noexcept;

/// Intensities (sigma, m/s) and scale lengths (m) of the components u, v and w.
struct Intensities {
    std::array<double, 3> sigma{};
    std::array<double, 3> length{};
};

/// The low-altitude model (up to 1000 ft), at an altitude in metres (clamped to 10 to 1000
/// ft), for a wind speed at 20 ft in m/s. The same for both forms.
Intensities low_altitude(double altitude, double wind_speed_20ft) noexcept;

/// The medium- and high-altitude model (from 2000 ft), at an altitude in metres: the scale
/// lengths of the form, and the intensity of MIL-F-8785C's figure 7 for the probability of
/// exceedance, one of 0.2, 0.1, 1e-2, 1e-3, 1e-4, 1e-5 and 1e-6.
Intensities high_altitude(Form form, double altitude, double probability);

/// Whether figure 7 has a curve for this probability of exceedance.
bool tabulated_probability(double probability) noexcept;

} // namespace flukt::turbulence
