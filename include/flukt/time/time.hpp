#pragma once

// Dates and time scales.
//
// Simulation time is SI seconds since an epoch: it runs at the rate of TAI and TT. The epoch is
// a calendar date in one of the time scales below. Conversions between the scales use ERFA,
// including leap seconds; a build without ERFA knows only UTC, and treats it as uniform.

#include <optional>
#include <string>
#include <string_view>

namespace flukt {

/// A moment as a two-part Julian date. The two parts are kept apart for precision: `day` is
/// usually the Julian date of the preceding midnight (ending in .5) and `fraction` the rest, but
/// any split with the right sum is valid.
struct JulianDate {
    double day = 2451545.0;
    double fraction = 0.0;

    /// The modified Julian date (JD - 2400000.5), to about a microsecond.
    double mjd() const noexcept { return (day - 2400000.5) + fraction; }
    /// The same moment `seconds` later, in the same uniform time scale.
    JulianDate plus_seconds(double seconds) const noexcept {
        return {day, fraction + seconds / 86400.0};
    }
    /// Seconds from `earlier` to this moment, in the same uniform time scale.
    double seconds_since(const JulianDate& earlier) const noexcept {
        return ((day - earlier.day) + (fraction - earlier.fraction)) * 86400.0;
    }
};

/// The time scales Flukt knows.
enum class TimeScale {
    utc, ///< Coordinated Universal Time: TAI minus the leap seconds.
    tai, ///< International Atomic Time.
    tt,  ///< Terrestrial Time: TAI + 32.184 s.
    tdb, ///< Barycentric Dynamical Time, at the geocentre: TT plus up to 1.7 ms, periodic.
    gps, ///< GPS time: TAI - 19 s.
    ut1  ///< Universal Time: the Earth's rotation angle as a time.
};

std::string_view to_string(TimeScale scale) noexcept;

/// True if this build has ERFA, and so leap seconds and the scales other than UTC.
bool has_time_scales() noexcept;

/// A date written in a time scale, as parsed from text.
struct DateInScale {
    JulianDate date; ///< In `scale`. For UTC, a day with a leap second has 86401 seconds.
    TimeScale scale = TimeScale::utc;
};

/// Parses an ISO 8601 date and time with its time scale: "2027-06-01T12:00:00Z" (UTC),
/// "2027-06-01T12:00:00.25 UTC", "2027-06-01 12:00:00 TT"; the scale is Z, UTC, TAI, TT, TDB or
/// GPS. A leap second (second 60) is accepted at the end of a UTC day that has one. Returns
/// nothing if the text is not of this form; without ERFA, also for scales other than UTC.
std::optional<DateInScale> parse_date(std::string_view text);

/// TAI - UTC in seconds, the accumulated leap seconds, at a UTC date. Throws flukt::Error
/// before 1960, where UTC is not defined, and without ERFA.
double tai_minus_utc(const JulianDate& utc);

/// Converts a date to TAI. `ut1_minus_utc` is used only for UT1. Throws flukt::Error without
/// ERFA, and for UTC before 1960.
JulianDate to_tai(const DateInScale& date, double ut1_minus_utc = 0.0);

/// Converts a TAI date to another scale. `ut1_minus_utc` is used only for UT1. Throws
/// flukt::Error without ERFA, and for UTC before 1960.
JulianDate from_tai(const JulianDate& tai, TimeScale scale, double ut1_minus_utc = 0.0);

/// The date as text, such as "2027-06-01T12:00:00.000 TT" or, for UTC,
/// "2027-06-01T12:00:00.000Z", with `decimals` digits of the second (0 to 9).
std::string format_date(const JulianDate& date, TimeScale scale, int decimals = 3);

/// A calendar date.
struct CivilDate {
    int year = 2000, month = 1, day = 1;
};

/// The calendar date of a modified Julian day number.
CivilDate civil_from_mjd(long mjd) noexcept;
/// The modified Julian day number of a calendar date.
long mjd_from_civil(const CivilDate& d) noexcept;
/// The day of the year, 1 to 366.
int day_of_year(const CivilDate& d) noexcept;

/// The moment simulation time zero refers to, in every scale that does not need Earth
/// orientation data.
struct Epoch {
    std::string text;                 ///< As given.
    TimeScale scale = TimeScale::utc; ///< The scale it was given in.
    JulianDate utc;                   ///< The epoch in UTC.
    JulianDate tai;                   ///< In TAI; equal to `utc` without ERFA.
    JulianDate tt;                    ///< In TT; equal to `utc` without ERFA.
    bool scales = false;              ///< Whether `tai` and `tt` are known (ERFA).

    /// Reads an epoch written as for parse_date. Throws flukt::Error with an explanation if the
    /// text is not a valid date.
    static Epoch parse(std::string_view text);
};

} // namespace flukt
