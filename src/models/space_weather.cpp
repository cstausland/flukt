#include <flukt/core/error.hpp>
#include <flukt/models/space_weather.hpp>

#include <charconv>
#include <cmath>
#include <limits>
#include <locale>
#include <map>
#include <sstream>

namespace flukt {

namespace {

constexpr double nan = std::numeric_limits<double>::quiet_NaN();

/// Reads all of the text as a number. Where the standard library cannot read floating-point
/// numbers with from_chars (macOS, WebAssembly), a stream in the "C" locale reads it.
bool parse_number(std::string_view text, double& value) {
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
#else
    std::istringstream in{std::string(text)};
    in.imbue(std::locale::classic());
    in >> value;
    return !in.fail() && in.peek() == std::char_traits<char>::eof();
#endif
}

std::vector<std::string_view> split(std::string_view line) {
    std::vector<std::string_view> fields;
    std::size_t start = 0;
    while (true) {
        const std::size_t comma = line.find(',', start);
        fields.push_back(
            line.substr(start, comma == std::string_view::npos ? comma : comma - start));
        if (comma == std::string_view::npos) {
            return fields;
        }
        start = comma + 1;
    }
}

/// A number, or NaN for an empty field.
double number(std::string_view s, int line) {
    while (!s.empty() && (s.back() == ' ' || s.back() == '\r')) {
        s.remove_suffix(1);
    }
    while (!s.empty() && s.front() == ' ') {
        s.remove_prefix(1);
    }
    if (s.empty()) {
        return nan;
    }
    double v = 0.0;
    if (!parse_number(s, v)) {
        throw Error("space weather file, line " + std::to_string(line) + ": '" + std::string(s) +
                    "' is not a number");
    }
    return v;
}

} // namespace

SpaceWeather SpaceWeather::parse_celestrak(std::string_view text) {
    std::istringstream in{std::string(text)};
    std::string header;
    std::getline(in, header);
    const std::vector<std::string_view> names = split(header);
    std::map<std::string, std::size_t, std::less<>> column;
    for (std::size_t i = 0; i < names.size(); ++i) {
        std::string name(names[i]);
        while (!name.empty() && (name.back() == '\r' || name.back() == ' ')) {
            name.pop_back();
        }
        column[name] = i;
    }
    const char* needed[] = {"DATE",
                            "AP1",
                            "AP2",
                            "AP3",
                            "AP4",
                            "AP5",
                            "AP6",
                            "AP7",
                            "AP8",
                            "AP_AVG",
                            "F10.7_OBS",
                            "F10.7_DATA_TYPE",
                            "F10.7_OBS_CENTER81"};
    for (const char* n : needed) {
        if (column.find(n) == column.end()) {
            throw Error(std::string("not CelesTrak's space weather file (SW-All.csv): it has no "
                                    "column ") +
                        n);
        }
    }
    struct Row {
        long mjd;
        bool monthly;
        Day day;
        bool predicted = false;
    };
    std::vector<Row> rows;
    std::string line;
    int line_number = 1;
    while (std::getline(in, line)) {
        ++line_number;
        if (line.empty() || line == "\r") {
            continue;
        }
        const std::vector<std::string_view> f = split(line);
        if (f.size() < names.size()) {
            throw Error("space weather file, line " + std::to_string(line_number) +
                        ": too few columns");
        }
        const std::string_view date = f[column.at("DATE")];
        int y = 0, m = 0, d = 0;
        if (date.size() != 10 || date[4] != '-' || date[7] != '-' ||
            std::from_chars(date.data(), date.data() + 4, y).ec != std::errc{} ||
            std::from_chars(date.data() + 5, date.data() + 7, m).ec != std::errc{} ||
            std::from_chars(date.data() + 8, date.data() + 10, d).ec != std::errc{}) {
            throw Error("space weather file, line " + std::to_string(line_number) + ": the date '" +
                        std::string(date) + "' is not YYYY-MM-DD");
        }
        Row r{mjd_from_civil({y, m, d}), false, {}, false};
        std::string_view type = f[column.at("F10.7_DATA_TYPE")];
        while (!type.empty() && (type.back() == '\r' || type.back() == ' ')) {
            type.remove_suffix(1);
        }
        r.monthly = type == "PRM";
        r.predicted = type == "PRD" || type == "PRM";
        r.day.f107 = number(f[column.at("F10.7_OBS")], line_number);
        r.day.f107_center81 = number(f[column.at("F10.7_OBS_CENTER81")], line_number);
        r.day.ap_daily = number(f[column.at("AP_AVG")], line_number);
        for (int k = 0; k < 8; ++k) {
            r.day.ap[static_cast<std::size_t>(k)] =
                number(f[column.at("AP" + std::to_string(k + 1))], line_number);
        }
        if (!rows.empty() && r.mjd <= rows.back().mjd) {
            throw Error("space weather file, line " + std::to_string(line_number) +
                        ": the dates do not increase");
        }
        rows.push_back(r);
    }
    if (rows.empty()) {
        throw Error("the space weather file has no data");
    }
    SpaceWeather sw;
    sw.first_ = rows.front().mjd;
    sw.last_ap_ = sw.first_ - 1;
    sw.first_predicted_ = rows.back().mjd + 1;
    for (const Row& r : rows) {
        if (r.predicted) {
            sw.first_predicted_ = r.mjd;
            break;
        }
    }
    for (const Row& r : rows) {
        // A daily row stands for its day. A monthly one stands for the days from the end of
        // the rows before it to the end of its month: the daily predictions end a day or two
        // before the first month of monthly ones begins.
        long end = r.mjd + 1;
        if (r.monthly) {
            const CivilDate c = civil_from_mjd(r.mjd);
            end = mjd_from_civil(
                {c.month == 12 ? c.year + 1 : c.year, c.month == 12 ? 1 : c.month + 1, 1});
        }
        // Days the daily rows skip have no data.
        while (!r.monthly && sw.first_ + static_cast<long>(sw.days_.size()) < r.mjd) {
            Day missing;
            missing.f107 = missing.f107_center81 = missing.ap_daily = nan;
            missing.ap.fill(nan);
            sw.days_.push_back(missing);
        }
        for (long day = sw.first_ + static_cast<long>(sw.days_.size()); day < end; ++day) {
            sw.days_.push_back(r.day);
        }
        if (!r.monthly && std::isfinite(r.day.ap_daily)) {
            sw.last_ap_ = r.mjd;
        }
    }
    return sw;
}

const SpaceWeather::Day* SpaceWeather::day(long mjd) const noexcept {
    if (mjd < first_ || mjd > last_day()) {
        return nullptr;
    }
    return &days_[static_cast<std::size_t>(mjd - first_)];
}

double SpaceWeather::ap3(long interval) const noexcept {
    const long d = interval >= 0 ? interval / 8 : -((-interval + 7) / 8);
    const Day* day_data = day(d);
    return day_data != nullptr ? day_data->ap[static_cast<std::size_t>(interval - d * 8)] : nan;
}

SolarActivity SpaceWeather::at(double mjd_utc) const noexcept {
    SolarActivity a;
    const double whole = std::floor(mjd_utc);
    const auto d = static_cast<long>(whole);
    const Day* today = day(d);
    const Day* yesterday = day(d - 1);
    a.f107 = yesterday != nullptr ? yesterday->f107 : nan;
    a.f107a = today != nullptr ? today->f107_center81 : nan;
    a.ap[0] = today != nullptr ? today->ap_daily : nan;
    // The 3-hour interval of UTC that holds the moment.
    const long k = d * 8 + std::min(7L, static_cast<long>(std::floor((mjd_utc - whole) * 8.0)));
    for (int i = 0; i < 4; ++i) {
        a.ap[static_cast<std::size_t>(i) + 1] = ap3(k - i);
    }
    double early = 0.0, earlier = 0.0;
    for (int i = 0; i < 8; ++i) {
        early += ap3(k - 4 - i);
        earlier += ap3(k - 12 - i);
    }
    a.ap[5] = early / 8.0;
    a.ap[6] = earlier / 8.0;
    return a;
}

} // namespace flukt
