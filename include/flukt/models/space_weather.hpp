#pragma once

// Solar and geomagnetic activity by day, as thermosphere models need it.

#include <flukt/time/time.hpp>

#include <array>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// The inputs of NRLMSISE-00 that describe the Sun and the Earth's magnetic field at a moment.
/// A value the data do not have is NaN.
struct SolarActivity {
    double f107 = 0.0;  ///< F10.7 of the previous day, observed (not adjusted to 1 AU)
    double f107a = 0.0; ///< 81-day mean of the observed F10.7, centred on the day
    /// Ap: the daily value; the 3-hour values now and 3, 6 and 9 hours before; the means of the
    /// eight 3-hour values 12 to 33 and 36 to 57 hours before.
    std::array<double, 7> ap{};
};

/// Daily solar and geomagnetic indices, read from CelesTrak's space weather file (SW-All.csv
/// or SW-Last5Years.csv, https://celestrak.org/SpaceData/). Its daily rows hold observations
/// and predictions for about six weeks ahead. Its monthly predictions further ahead, which have
/// F10.7 but no Ap, stand for every day of their month, and for the days between the last daily
/// row and the first month.
class SpaceWeather {
public:
    /// Reads the file's text. Throws flukt::Error if it is not such a file.
    static SpaceWeather parse_celestrak(std::string_view text);

    /// The indices at a UTC moment, given as a modified Julian date. The 3-hour values of Ap
    /// are those of the 3-hour intervals of UTC that contain the moment and precede it.
    SolarActivity at(double mjd_utc) const noexcept;

    /// The first and last day covered, as modified Julian day numbers.
    long first_day() const noexcept { return first_; }
    long last_day() const noexcept { return first_ + static_cast<long>(days_.size()) - 1; }
    /// The last day with Ap.
    long last_day_with_ap() const noexcept { return last_ap_; }
    /// The first day of predictions (daily or monthly), or a day after the last if there are
    /// none.
    long first_predicted_day() const noexcept { return first_predicted_; }

private:
    struct Day {
        double f107 = 0.0, f107_center81 = 0.0, ap_daily = 0.0;
        std::array<double, 8> ap{};
    };
    double ap3(long interval) const noexcept;
    const Day* day(long mjd) const noexcept;

    long first_ = 0;
    long last_ap_ = 0;
    long first_predicted_ = 0;
    std::vector<Day> days_;
};

} // namespace flukt
