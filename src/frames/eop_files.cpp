// Earth orientation data in the file formats of the IERS.

#include <flukt/core/error.hpp>
#include <flukt/frames/orientation.hpp>

#include <charconv>
#include <cmath>
#include <limits>
#include <locale>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

namespace flukt {

namespace {

constexpr double nan = std::numeric_limits<double>::quiet_NaN();
constexpr double arcsecond = std::numbers::pi / (180.0 * 3600.0);

std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) {
        s.remove_suffix(1);
    }
    return s;
}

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

/// The number in columns [begin, end) of a line (zero-based), or NaN if they are blank or the
/// line is shorter. Throws for anything else that is not a number.
double column(std::string_view line, std::size_t begin, std::size_t end, int line_number) {
    if (line.size() <= begin) {
        return nan;
    }
    const std::string_view s = trim(line.substr(begin, std::min(end, line.size()) - begin));
    if (s.empty()) {
        return nan;
    }
    double v = 0.0;
    // A leading '.' (".143000") is not accepted by from_chars on every platform.
    std::string text(s);
    if (text.front() == '.') {
        text.insert(0, "0");
    } else if (text.size() > 1 && text.front() == '-' && text[1] == '.') {
        text.insert(1, "0");
    }
    if (!parse_number(text, v)) {
        throw Error("line " + std::to_string(line_number) + ": '" + std::string(s) +
                    "' is not a number");
    }
    return v;
}

std::vector<std::string_view> lines_of(std::string_view text) {
    std::vector<std::string_view> out;
    std::size_t start = 0;
    while (start < text.size()) {
        std::size_t end = text.find('\n', start);
        if (end == std::string_view::npos) {
            end = text.size();
        }
        out.push_back(text.substr(start, end - start));
        start = end + 1;
    }
    return out;
}

void add_row(EarthOrientationData& d, double mjd, double ut1, double lod, double x, double y,
             double dx, double dy) {
    d.mjd.push_back(mjd);
    d.ut1_minus_utc.push_back(ut1);
    d.lod.push_back(lod);
    d.x.push_back(x);
    d.y.push_back(y);
    d.dx.push_back(dx);
    d.dy.push_back(dy);
}

/// finals2000A: fixed columns (readme.finals2000A of the IERS). Bulletin A: polar motion in
/// columns 19-27 and 38-46 (arcseconds), UT1 - UTC in 59-68 (s), the length of day in 80-86
/// (ms), the celestial pole offsets in 98-106 and 117-125 (milliarcseconds), each after a flag
/// I (IERS) or P (prediction). Bulletin B: polar motion in 135-144 and 145-154, UT1 - UTC in
/// 155-165, pole offsets in 166-175 and 176-185.
EarthOrientationFile read_finals(const std::vector<std::string_view>& lines) {
    EarthOrientationFile f{{}, "finals2000A", nan};
    int number = 0;
    for (std::string_view line : lines) {
        ++number;
        if (trim(line).empty()) {
            continue;
        }
        const double mjd = column(line, 7, 15, number);
        if (!std::isfinite(mjd)) {
            throw Error("line " + std::to_string(number) + " has no date in columns 8-15");
        }
        // Rows beyond the predictions have the date alone.
        if (line.size() < 68 || line[16] == ' ' || line[57] == ' ') {
            continue;
        }
        if ((line[16] == 'P' || line[57] == 'P') && !std::isfinite(f.predictions_from)) {
            f.predictions_from = mjd;
        }
        double x = column(line, 18, 27, number), y = column(line, 37, 46, number);
        double ut1 = column(line, 58, 68, number);
        const double lod = column(line, 79, 86, number) / 1000.0;
        double dx = column(line, 97, 106, number) / 1000.0;
        double dy = column(line, 116, 125, number) / 1000.0;
        const double bx = column(line, 134, 144, number), by = column(line, 144, 154, number);
        const double but1 = column(line, 154, 165, number);
        if (std::isfinite(bx) && std::isfinite(by) && std::isfinite(but1)) {
            x = bx;
            y = by;
            ut1 = but1;
            const double bdx = column(line, 165, 175, number) / 1000.0;
            const double bdy = column(line, 175, 185, number) / 1000.0;
            if (std::isfinite(bdx) && std::isfinite(bdy)) {
                dx = bdx;
                dy = bdy;
            }
        }
        add_row(f.data, mjd, ut1, lod, x * arcsecond, y * arcsecond, dx * arcsecond,
                dy * arcsecond);
    }
    return f;
}

/// EOP 20 C04: after comment lines, YR MM DD HH MJD x y UT1-UTC dX dY xrt yrt LOD and their
/// errors; angles in arcseconds, times in seconds.
EarthOrientationFile read_c04(const std::vector<std::string_view>& lines) {
    EarthOrientationFile f{{}, "EOP 20 C04", nan};
    int number = 0;
    for (std::string_view line : lines) {
        ++number;
        const std::string_view t = trim(line);
        if (t.empty() || t.front() == '#') {
            continue;
        }
        std::vector<double> v;
        std::size_t i = 0;
        while (i < t.size() && v.size() < 13) {
            while (i < t.size() && t[i] == ' ') {
                ++i;
            }
            std::size_t j = i;
            while (j < t.size() && t[j] != ' ') {
                ++j;
            }
            v.push_back(column(t, i, j, number));
            i = j;
        }
        if (v.size() < 13) {
            throw Error("line " + std::to_string(number) + " has fewer than 13 columns");
        }
        add_row(f.data, v[4], v[7], v[12], v[5] * arcsecond, v[6] * arcsecond, v[8] * arcsecond,
                v[9] * arcsecond);
    }
    return f;
}

} // namespace

EarthOrientationFile read_earth_orientation(std::string_view text) {
    const std::vector<std::string_view> lines = lines_of(text);
    bool c04 = false;
    for (std::string_view line : lines) {
        if (!line.empty() && line.front() == '#') {
            c04 = c04 || line.find("C04") != std::string_view::npos;
        }
    }
    EarthOrientationFile f;
    try {
        f = c04 ? read_c04(lines) : read_finals(lines);
    } catch (const Error& e) {
        throw Error(std::string("not Earth orientation data of the IERS (finals2000A or EOP 20 "
                                "C04): ") +
                    e.what());
    }
    if (f.data.mjd.size() < 2) {
        throw Error("not Earth orientation data of the IERS (finals2000A or EOP 20 C04): it has "
                    "fewer than two rows of values");
    }
    for (std::size_t i = 0; i + 1 < f.data.mjd.size(); ++i) {
        if (!(f.data.mjd[i + 1] > f.data.mjd[i])) {
            throw Error("the dates of the Earth orientation data do not increase at MJD " +
                        std::to_string(f.data.mjd[i + 1]));
        }
    }
    return f;
}

} // namespace flukt
