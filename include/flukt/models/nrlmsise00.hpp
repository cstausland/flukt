// NRLMSISE-00, the empirical model of the neutral atmosphere from the ground to the exosphere
// of Picone, Hedin and Drob (Naval Research Laboratory, 2001).
#pragma once

#include <array>

namespace flukt {

/// The inputs of NRLMSISE-00, in the model's own units.
struct Nrlmsise00Input {
    int day_of_year = 1;           ///< 1 to 366 (the model does not use the year)
    double seconds = 0.0;          ///< Universal time, seconds of the day
    double altitude = 0.0;         ///< Geodetic altitude, km
    double latitude = 0.0;         ///< Geodetic latitude, degrees
    double longitude = 0.0;        ///< Longitude, degrees
    double local_solar_time = 0.0; ///< Hours; usually seconds / 3600 + longitude / 15
    double f107a = 150.0;          ///< 81-day mean of the F10.7 flux, centred on the day
    double f107 = 150.0;           ///< F10.7 flux of the previous day
    /// Ap: the daily value first; with `ap_history`, then the 3-hour values now and 3, 6 and 9
    /// hours before, and the means of the eight 3-hour values 12 to 33 and 36 to 57 hours before.
    std::array<double, 7> ap{4.0, 4.0, 4.0, 4.0, 4.0, 4.0, 4.0};
    bool ap_history = false; ///< Use the 3-hour history of Ap (the model's switch 9 = -1)
};

/// The outputs of NRLMSISE-00, in SI units.
struct Nrlmsise00Output {
    // Number densities, 1/m^3.
    double he = 0.0, o = 0.0, n2 = 0.0, o2 = 0.0, ar = 0.0, h = 0.0, n = 0.0;
    double anomalous_o = 0.0;            ///< Hot atomic oxygen and O+, which matter above 500 km
    double density = 0.0;                ///< Mass density without anomalous oxygen, kg/m^3
    double effective_density = 0.0;      ///< With anomalous oxygen, for drag (NRL's GTD7D), kg/m^3
    double exospheric_temperature = 0.0; ///< K
    double temperature = 0.0;            ///< At the altitude, K
};

/// NRLMSISE-00: NRL's GTD7 and GTD7D, with all switches on but switch 9, which `ap_history` sets.
/// Unlike NRL's code, it keeps nothing from one call to the next.
Nrlmsise00Output nrlmsise00(const Nrlmsise00Input& in) noexcept;

} // namespace flukt
