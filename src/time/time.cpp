#include <flukt/core/error.hpp>
#include <flukt/time/time.hpp>

#include <array>
#include <cmath>
#include <cstdio>

#if FLUKT_WITH_ERFA
#include <erfa.h>
#endif

namespace flukt {

namespace {

constexpr double utc_start_jd = 2436934.5;               // 1960 January 1, where UTC begins
[[maybe_unused]] constexpr double tt_minus_tai = 32.184; // s
[[maybe_unused]] constexpr double tai_minus_gps = 19.0;  // s

struct Fields {
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    double second = 0.0;
};

bool read_int(std::string_view text, std::size_t& pos, int digits, int& value) noexcept {
    value = 0;
    for (int i = 0; i < digits; ++i) {
        if (pos >= text.size() || text[pos] < '0' || text[pos] > '9') {
            return false;
        }
        value = value * 10 + (text[pos] - '0');
        ++pos;
    }
    return true;
}

bool expect(std::string_view text, std::size_t& pos, char c) noexcept {
    if (pos < text.size() && text[pos] == c) {
        ++pos;
        return true;
    }
    return false;
}

/// Reads "YYYY-MM-DD[T ]hh:mm:ss[.fff]" and the scale after it.
std::optional<std::pair<Fields, TimeScale>> read_fields(std::string_view text) {
    std::size_t pos = 0;
    Fields f;
    int second = 0;
    if (!read_int(text, pos, 4, f.year) || !expect(text, pos, '-') ||
        !read_int(text, pos, 2, f.month) || !expect(text, pos, '-') ||
        !read_int(text, pos, 2, f.day) || !(expect(text, pos, 'T') || expect(text, pos, ' ')) ||
        !read_int(text, pos, 2, f.hour) || !expect(text, pos, ':') ||
        !read_int(text, pos, 2, f.minute) || !expect(text, pos, ':') ||
        !read_int(text, pos, 2, second)) {
        return std::nullopt;
    }
    // The fraction of the second, digit by digit, so that "0.1" is the nearest double to 0.1.
    std::string digits;
    if (expect(text, pos, '.')) {
        while (pos < text.size() && text[pos] >= '0' && text[pos] <= '9') {
            digits += text[pos++];
        }
        if (digits.empty()) {
            return std::nullopt;
        }
    }
    f.second = second + (digits.empty() ? 0.0 : std::stod("0." + digits));
    TimeScale scale;
    const std::string_view rest = text.substr(pos);
    if (rest == "Z" || rest == " UTC") {
        scale = TimeScale::utc;
    } else if (rest == " TAI") {
        scale = TimeScale::tai;
    } else if (rest == " TT") {
        scale = TimeScale::tt;
    } else if (rest == " TDB") {
        scale = TimeScale::tdb;
    } else if (rest == " GPS") {
        scale = TimeScale::gps;
    } else {
        return std::nullopt;
    }
    if (f.month < 1 || f.month > 12 || f.day < 1 || f.day > 31 || f.hour > 23 || f.minute > 59 ||
        f.second >= 61.0) {
        return std::nullopt;
    }
    return std::make_pair(f, scale);
}

#if !FLUKT_WITH_ERFA
/// Julian day number of a date in the Gregorian calendar, for builds without ERFA.
long julian_day_number(int year, int month, int day) {
    const int a = (14 - month) / 12;
    const int y = year + 4800 - a;
    const int m = month + 12 * a - 3;
    return day + (153 * m + 2) / 5 + 365L * y + y / 4 - y / 100 + y / 400 - 32045;
}

[[noreturn]] void no_erfa(const char* what) {
    throw Error(std::string(what) + " needs ERFA, which this build of Flukt does not have");
}
#endif

void check_utc(const JulianDate& utc) {
    if (utc.day + utc.fraction < utc_start_jd) {
        throw Error("UTC is defined from 1960 on; give earlier dates in TT or TAI");
    }
}

#if FLUKT_WITH_ERFA
void check_status(int status, const char* what) {
    if (status < 0) {
        throw Error(std::string("ERFA could not convert the date (") + what + ", status " +
                    std::to_string(status) + ")");
    }
}

/// TDB - TT at the geocentre, in seconds.
double tdb_minus_tt(const JulianDate& date) {
    return eraDtdb(date.day, date.fraction, 0.0, 0.0, 0.0, 0.0);
}
#endif

} // namespace

std::string_view to_string(TimeScale scale) noexcept {
    switch (scale) {
    case TimeScale::utc:
        return "UTC";
    case TimeScale::tai:
        return "TAI";
    case TimeScale::tt:
        return "TT";
    case TimeScale::tdb:
        return "TDB";
    case TimeScale::gps:
        return "GPS";
    case TimeScale::ut1:
        return "UT1";
    }
    return "?";
}

bool has_time_scales() noexcept {
#if FLUKT_WITH_ERFA
    return true;
#else
    return false;
#endif
}

std::optional<DateInScale> parse_date(std::string_view text) {
    const auto fields = read_fields(text);
    if (!fields) {
        return std::nullopt;
    }
    const auto& [f, scale] = *fields;
    DateInScale out;
    out.scale = scale;
#if FLUKT_WITH_ERFA
    // ERFA knows the length of each UTC day, so it accepts second 60 only on leap-second days.
    double d1 = 0.0, d2 = 0.0;
    const int status = eraDtf2d(scale == TimeScale::utc ? "UTC" : "TAI", f.year, f.month, f.day,
                                f.hour, f.minute, f.second, &d1, &d2);
    if (status < 0 || status >= 2) {
        return std::nullopt;
    }
    out.date = {d1, d2};
#else
    if (scale != TimeScale::utc || f.second >= 60.0) {
        return std::nullopt;
    }
    out.date.day = static_cast<double>(julian_day_number(f.year, f.month, f.day)) - 0.5;
    out.date.fraction = (f.hour + (f.minute + f.second / 60.0) / 60.0) / 24.0;
#endif
    return out;
}

double tai_minus_utc(const JulianDate& utc) {
    check_utc(utc);
#if FLUKT_WITH_ERFA
    // From the calendar date: on a day that ends with a leap second, the fraction of a UTC
    // date counts 86401 seconds, so differences of two-part dates are not TAI - UTC there.
    int year = 0, month = 0, day = 0;
    double fraction = 0.0;
    check_status(eraJd2cal(utc.day, utc.fraction, &year, &month, &day, &fraction), "UTC date");
    double delta = 0.0;
    check_status(eraDat(year, month, day, fraction, &delta), "leap seconds");
    return delta;
#else
    no_erfa("Leap seconds");
#endif
}

JulianDate to_tai(const DateInScale& d, double ut1_minus_utc) {
#if FLUKT_WITH_ERFA
    const JulianDate& x = d.date;
    double a = 0.0, b = 0.0;
    switch (d.scale) {
    case TimeScale::tai:
        return x;
    case TimeScale::utc:
        check_utc(x);
        check_status(eraUtctai(x.day, x.fraction, &a, &b), "UTC to TAI");
        return {a, b};
    case TimeScale::tt:
        return x.plus_seconds(-tt_minus_tai);
    case TimeScale::gps:
        return x.plus_seconds(tai_minus_gps);
    case TimeScale::tdb: {
        // TDB - TT depends so weakly on the date that evaluating it at TDB instead of TT
        // changes it by about 1e-14 s.
        const JulianDate tt = x.plus_seconds(-tdb_minus_tt(x));
        return tt.plus_seconds(-tt_minus_tai);
    }
    case TimeScale::ut1: {
        // UT1 to UTC needs UTC's day length, which UT1 - UTC barely changes: iterate once.
        double u1 = 0.0, u2 = 0.0;
        check_status(eraUt1utc(x.day, x.fraction, ut1_minus_utc, &u1, &u2), "UT1 to UTC");
        return to_tai({{u1, u2}, TimeScale::utc});
    }
    }
    return x;
#else
    (void)ut1_minus_utc;
    if (d.scale == TimeScale::tai) {
        return d.date;
    }
    no_erfa("Converting between time scales");
#endif
}

JulianDate from_tai(const JulianDate& tai, TimeScale scale, double ut1_minus_utc) {
#if FLUKT_WITH_ERFA
    double a = 0.0, b = 0.0;
    switch (scale) {
    case TimeScale::tai:
        return tai;
    case TimeScale::utc: {
        check_status(eraTaiutc(tai.day, tai.fraction, &a, &b), "TAI to UTC");
        const JulianDate utc{a, b};
        check_utc(utc);
        return utc;
    }
    case TimeScale::tt:
        return tai.plus_seconds(tt_minus_tai);
    case TimeScale::gps:
        return tai.plus_seconds(-tai_minus_gps);
    case TimeScale::tdb: {
        const JulianDate tt = tai.plus_seconds(tt_minus_tai);
        return tt.plus_seconds(tdb_minus_tt(tt));
    }
    case TimeScale::ut1: {
        const JulianDate utc = from_tai(tai, TimeScale::utc);
        check_status(eraUtcut1(utc.day, utc.fraction, ut1_minus_utc, &a, &b), "UTC to UT1");
        return {a, b};
    }
    }
    return tai;
#else
    (void)ut1_minus_utc;
    if (scale == TimeScale::tai) {
        return tai;
    }
    no_erfa("Converting between time scales");
#endif
}

std::string format_date(const JulianDate& date, TimeScale scale, int decimals) {
    decimals = std::min(std::max(decimals, 0), 9);
    int year = 0, month = 0, day = 0;
    std::array<int, 4> hmsf{};
#if FLUKT_WITH_ERFA
    // "UTC" makes ERFA write 23:59:60 during a leap second.
    check_status(eraD2dtf(scale == TimeScale::utc ? "UTC" : "TAI", decimals, date.day,
                          date.fraction, &year, &month, &day, hmsf.data()),
                 "formatting a date");
#else
    // The Gregorian date of the Julian day number (Richards' algorithm), then the time of day,
    // rounded to the requested digits.
    const double whole = std::floor(date.day + 0.5);
    double fraction = (date.day + 0.5 - whole) + date.fraction;
    const double day_shift = std::floor(fraction);
    fraction -= day_shift;
    const double scale10 = std::pow(10.0, decimals);
    double units = std::round(fraction * 86400.0 * scale10);
    long jdn = static_cast<long>(whole + day_shift);
    if (units >= 86400.0 * scale10) {
        units -= 86400.0 * scale10;
        ++jdn;
    }
    const long f = jdn + 1401 + (((4 * jdn + 274277) / 146097) * 3) / 4 - 38;
    const long e = 4 * f + 3;
    const long h = 5 * ((e % 1461) / 4) + 2;
    day = static_cast<int>((h % 153) / 5 + 1);
    month = static_cast<int>((h / 153 + 2) % 12 + 1);
    year = static_cast<int>(e / 1461 - 4716 + (14 - month) / 12);
    const auto per_second = static_cast<long long>(scale10);
    const auto u = static_cast<long long>(units);
    hmsf[3] = static_cast<int>(u % per_second);
    long long seconds = u / per_second;
    hmsf[2] = static_cast<int>(seconds % 60);
    seconds /= 60;
    hmsf[1] = static_cast<int>(seconds % 60);
    hmsf[0] = static_cast<int>(seconds / 60);
#endif
    char buffer[64];
    std::snprintf(buffer, sizeof buffer, "%04d-%02d-%02dT%02d:%02d:%02d", year, month, day, hmsf[0],
                  hmsf[1], hmsf[2]);
    std::string out = buffer;
    if (decimals > 0) {
        std::snprintf(buffer, sizeof buffer, ".%0*d", decimals, hmsf[3]);
        out += buffer;
    }
    if (scale == TimeScale::utc) {
        out += "Z";
    } else {
        out += " ";
        out += to_string(scale);
    }
    return out;
}

Epoch Epoch::parse(std::string_view text) {
    const auto d = parse_date(text);
    if (!d) {
        if (!has_time_scales()) {
            throw Error("expected a UTC date and time such as \"2027-06-01T12:00:00Z\" (this "
                        "build has no ERFA, so only UTC is available)");
        }
        throw Error("expected a date and time with its time scale, such as "
                    "\"2027-06-01T12:00:00Z\" (UTC) or \"2027-06-01T12:00:00 TT\"; the scales "
                    "are UTC (Z), TAI, TT, TDB and GPS, and a second of 60 is accepted only at "
                    "the end of a day with a leap second");
    }
    Epoch e;
    e.text = std::string(text);
    e.scale = d->scale;
    if (has_time_scales()) {
        e.tai = to_tai(*d);
        e.tt = from_tai(e.tai, TimeScale::tt);
        e.utc = from_tai(e.tai, TimeScale::utc);
        e.scales = true;
    } else {
        e.utc = d->date;
        e.tai = d->date;
        e.tt = d->date;
    }
    return e;
}

namespace {

/// Days from 1970-01-01 to a civil date, and back (H. Hinnant's algorithms).
long days_from_civil(int y, int m, int d) noexcept {
    y -= m <= 2 ? 1 : 0;
    const long era = (y >= 0 ? y : y - 399) / 400;
    const long yoe = y - era * 400;
    const long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

constexpr long mjd_of_1970 = 40587;

} // namespace

CivilDate civil_from_mjd(long mjd) noexcept {
    const long z = mjd - mjd_of_1970 + 719468;
    const long era = (z >= 0 ? z : z - 146096) / 146097;
    const long doe = z - era * 146097;
    const long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long mp = (5 * doy + 2) / 153;
    const long d = doy - (153 * mp + 2) / 5 + 1;
    const long m = mp < 10 ? mp + 3 : mp - 9;
    const long y = yoe + era * 400 + (m <= 2 ? 1 : 0);
    return {static_cast<int>(y), static_cast<int>(m), static_cast<int>(d)};
}

long mjd_from_civil(const CivilDate& d) noexcept {
    return days_from_civil(d.year, d.month, d.day) + mjd_of_1970;
}

int day_of_year(const CivilDate& d) noexcept {
    return static_cast<int>(mjd_from_civil(d) - mjd_from_civil({d.year, 1, 1})) + 1;
}

} // namespace flukt
