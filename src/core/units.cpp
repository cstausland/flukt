#include <flukt/core/error.hpp>
#include <flukt/core/units.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace flukt {

namespace {

using Dimension = std::array<int, 8>;

/// The powers of metre, kilogram, second, ampere, kelvin, mole, candela and radian, each
/// stored twice over so that square roots (noise densities per sqrt(Hz)) are whole.
constexpr Dimension dim(int m, int kg, int s, int a = 0, int k = 0, int mol = 0, int cd = 0,
                        int rad = 0) {
    return {2 * m, 2 * kg, 2 * s, 2 * a, 2 * k, 2 * mol, 2 * cd, 2 * rad};
}

/// A power stored twice over, as text: 2 is "1", 3 is "1.5", -1 is "-0.5".
std::string power_text(int twice) {
    const std::string whole = std::to_string(std::abs(twice) / 2);
    return (twice < 0 ? "-" : "") + whole + (twice % 2 != 0 ? ".5" : "");
}

/// "a" or "an", with the word.
std::string with_article(const std::string& word) {
    const bool vowel = !word.empty() && std::string_view("aeiou").find(word[0]) != std::string_view::npos;
    return (vowel ? "an " : "a ") + word;
}

constexpr Dimension none = dim(0, 0, 0);
constexpr Dimension length = dim(1, 0, 0);
constexpr Dimension mass = dim(0, 1, 0);
constexpr Dimension time_ = dim(0, 0, 1);
constexpr Dimension temperature = dim(0, 0, 0, 0, 1);
constexpr Dimension angle = dim(0, 0, 0, 0, 0, 0, 0, 1);
constexpr Dimension force = dim(1, 1, -2);
constexpr Dimension pressure = dim(-1, 1, -2);

constexpr double pi = std::numbers::pi;
constexpr double foot = 0.3048;
constexpr double inch = 0.0254;
constexpr double pound = 0.45359237;
constexpr double standard_gravity = 9.80665;
constexpr double pound_force = pound * standard_gravity;
constexpr double mercury = 13595.1 * standard_gravity; // conventional: Pa per metre of mercury

std::vector<UnitSymbol> make_symbols() {
    return {
        // Length
        {"m", "metre", 1.0, 0.0, length, true},
        {"ft", "foot", foot, 0.0, length, false},
        {"in", "inch", inch, 0.0, length, false},
        {"yd", "yard", 0.9144, 0.0, length, false},
        {"mi", "mile", 1609.344, 0.0, length, false},
        {"nmi", "nautical mile", 1852.0, 0.0, length, false},
        {"NM", "nautical mile", 1852.0, 0.0, length, false},
        {"au", "astronomical unit", 149597870700.0, 0.0, length, false},
        // Mass
        {"g", "gram", 1e-3, 0.0, mass, true},
        {"t", "tonne", 1000.0, 0.0, mass, false},
        {"lb", "pound", pound, 0.0, mass, false},
        {"lbm", "pound", pound, 0.0, mass, false},
        {"slug", "slug", pound_force / foot, 0.0, mass, false},
        // Time
        {"s", "second", 1.0, 0.0, time_, true},
        {"min", "minute", 60.0, 0.0, time_, false},
        {"h", "hour", 3600.0, 0.0, time_, false},
        {"d", "day", 86400.0, 0.0, time_, false},
        // Angle
        {"rad", "radian", 1.0, 0.0, angle, true},
        {"deg", "degree", pi / 180.0, 0.0, angle, false},
        {"\xC2\xB0", "degree", pi / 180.0, 0.0, angle, false},
        {"arcmin", "minute of arc", pi / 10800.0, 0.0, angle, false},
        {"arcsec", "second of arc", pi / 648000.0, 0.0, angle, false},
        {"rev", "revolution", 2.0 * pi, 0.0, angle, false},
        {"rpm", "revolution per minute", 2.0 * pi / 60.0, 0.0, dim(0, 0, -1, 0, 0, 0, 0, 1),
         false},
        // Temperature
        {"K", "kelvin", 1.0, 0.0, temperature, true},
        {"degC", "degree Celsius", 1.0, 273.15, temperature, false},
        {"\xC2\xB0" "C", "degree Celsius", 1.0, 273.15, temperature, false},
        {"degF", "degree Fahrenheit", 5.0 / 9.0, 459.67 * 5.0 / 9.0, temperature, false},
        {"\xC2\xB0" "F", "degree Fahrenheit", 5.0 / 9.0, 459.67 * 5.0 / 9.0, temperature, false},
        {"degR", "degree Rankine", 5.0 / 9.0, 0.0, temperature, false},
        // Speed and acceleration
        {"kt", "knot", 1852.0 / 3600.0, 0.0, dim(1, 0, -1), false},
        {"kn", "knot", 1852.0 / 3600.0, 0.0, dim(1, 0, -1), false},
        {"mph", "mile per hour", 0.44704, 0.0, dim(1, 0, -1), false},
        {"g0", "standard gravity", standard_gravity, 0.0, dim(1, 0, -2), false},
        // Force, pressure, energy, power
        {"N", "newton", 1.0, 0.0, force, true},
        {"lbf", "pound-force", pound_force, 0.0, force, false},
        {"kgf", "kilogram-force", standard_gravity, 0.0, force, false},
        {"Pa", "pascal", 1.0, 0.0, pressure, true},
        {"bar", "bar", 1e5, 0.0, pressure, true},
        {"atm", "standard atmosphere", 101325.0, 0.0, pressure, false},
        {"psi", "pound-force per square inch", pound_force / (inch * inch), 0.0, pressure, false},
        {"psf", "pound-force per square foot", pound_force / (foot * foot), 0.0, pressure, false},
        {"inHg", "inch of mercury", inch * mercury, 0.0, pressure, false},
        {"mmHg", "millimetre of mercury", 1e-3 * mercury, 0.0, pressure, false},
        {"J", "joule", 1.0, 0.0, dim(2, 1, -2), true},
        {"W", "watt", 1.0, 0.0, dim(2, 1, -3), true},
        {"Hz", "hertz", 1.0, 0.0, dim(0, 0, -1), true},
        {"sfu", "solar flux unit (1e-22 W/(m^2 Hz))", 1e-22, 0.0, dim(0, 1, -2), false},
        // Volume
        {"L", "litre", 1e-3, 0.0, dim(3, 0, 0), true},
        // Electricity and magnetism, amount, light
        {"A", "ampere", 1.0, 0.0, dim(0, 0, 0, 1), true},
        {"C", "coulomb", 1.0, 0.0, dim(0, 0, 1, 1), true},
        {"V", "volt", 1.0, 0.0, dim(2, 1, -3, -1), true},
        {"T", "tesla", 1.0, 0.0, dim(0, 1, -2, -1), true},
        {"mol", "mole", 1.0, 0.0, dim(0, 0, 0, 0, 0, 1), true},
        {"cd", "candela", 1.0, 0.0, dim(0, 0, 0, 0, 0, 0, 1), false},
        // Pure numbers
        {"%", "percent", 0.01, 0.0, none, false},
    };
}

struct Prefix {
    std::string_view symbol;
    double factor;
};

constexpr std::array<Prefix, 12> prefixes{{{"G", 1e9},
                                           {"M", 1e6},
                                           {"k", 1e3},
                                           {"h", 1e2},
                                           {"c", 1e-2},
                                           {"m", 1e-3},
                                           {"u", 1e-6},
                                           {"\xC2\xB5", 1e-6},
                                           {"\xCE\xBC", 1e-6},
                                           {"n", 1e-9},
                                           {"p", 1e-12},
                                           {"f", 1e-15}}};

const UnitSymbol* exact(std::string_view s) {
    for (const UnitSymbol& u : unit_symbols()) {
        if (u.symbol == s) {
            return &u;
        }
    }
    return nullptr;
}

/// One symbol, possibly with an SI prefix: its scale, offset and dimension.
std::optional<UnitSymbol> symbol(std::string_view s) {
    if (const UnitSymbol* u = exact(s)) {
        return *u;
    }
    for (const Prefix& p : prefixes) {
        if (s.size() > p.symbol.size() && s.starts_with(p.symbol)) {
            const UnitSymbol* u = exact(s.substr(p.symbol.size()));
            if (u != nullptr && u->prefixes) {
                UnitSymbol out = *u;
                out.scale *= p.factor;
                return out;
            }
        }
    }
    return std::nullopt;
}

/// Splits text at `separator`s outside parentheses.
std::vector<std::string_view> split_outside(std::string_view s, char separator) {
    std::vector<std::string_view> out;
    int depth = 0;
    std::size_t start = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        depth += s[i] == '(' ? 1 : (s[i] == ')' ? -1 : 0);
        if (depth == 0 && s[i] == separator) {
            out.push_back(s.substr(start, i - start));
            start = i + 1;
        }
    }
    out.push_back(s.substr(start));
    return out;
}

/// The factors of a product: separated by spaces, '*' or a middle dot, outside parentheses.
std::vector<std::string_view> factors(std::string_view s) {
    std::vector<std::string_view> out;
    int depth = 0;
    std::size_t i = 0;
    std::size_t start = 0;
    auto take = [&](std::size_t end) {
        if (end > start) {
            out.push_back(s.substr(start, end - start));
        }
    };
    while (i < s.size()) {
        depth += s[i] == '(' ? 1 : (s[i] == ')' ? -1 : 0);
        std::size_t sep = 0;
        if (depth == 0 && (s[i] == ' ' || s[i] == '*')) {
            sep = 1;
        } else if (depth == 0 && s.substr(i).starts_with("\xC2\xB7")) {
            sep = 2;
        }
        if (sep > 0) {
            take(i);
            i += sep;
            start = i;
        } else {
            ++i;
        }
    }
    take(s.size());
    return out;
}

/// A power after '^', stored twice over: "2" is 4, "-1" is -2, "0.5" is 1, "-1.5" is -3.
bool parse_power(std::string_view p, int& twice) {
    int sign = 1;
    if (!p.empty() && (p.front() == '-' || p.front() == '+')) {
        sign = p.front() == '-' ? -1 : 1;
        p.remove_prefix(1);
    }
    int whole = 0;
    std::size_t digits = 0;
    while (!p.empty() && p.front() >= '0' && p.front() <= '9' && digits < 2) {
        whole = 10 * whole + (p.front() - '0');
        p.remove_prefix(1);
        ++digits;
    }
    if (digits == 0 || !(p.empty() || p == ".5" || p == ".0")) {
        return false;
    }
    twice = sign * (2 * whole + (p == ".5" ? 1 : 0));
    return twice != 0;
}

/// One factor of a product: a symbol with a power ("m^2", "s^-1", "m\xC2\xB2"), or a square
/// root ("sqrt(Hz)"). `plain` is a symbol on its own, whose offset (degC) applies.
struct Factor {
    double scale = 1.0;
    double offset = 0.0;
    Dimension twice{};
    bool plain = false;
};

std::optional<Factor> parse_factor(std::string_view f) {
    Factor out;
    if (f.starts_with("sqrt(") && f.ends_with(")")) {
        const auto inner = parse_unit(f.substr(5, f.size() - 6));
        if (!inner || inner->offset != 0.0) {
            return std::nullopt;
        }
        out.scale = std::sqrt(inner->scale);
        for (std::size_t k = 0; k < out.twice.size(); ++k) {
            if (inner->dimension[k] % 2 != 0) {
                return std::nullopt; // a root of a root
            }
            out.twice[k] = inner->dimension[k] / 2;
        }
        return out;
    }
    std::string_view sym = f;
    int twice = 2;
    const std::size_t caret = f.find('^');
    if (caret != std::string_view::npos) {
        sym = f.substr(0, caret);
        if (!parse_power(f.substr(caret + 1), twice)) {
            return std::nullopt;
        }
    } else if (f.ends_with("\xC2\xB2")) {
        sym = f.substr(0, f.size() - 2);
        twice = 4;
    } else if (f.ends_with("\xC2\xB3")) {
        sym = f.substr(0, f.size() - 2);
        twice = 6;
    }
    if (sym.empty()) {
        return std::nullopt;
    }
    const auto u = symbol(sym);
    if (!u) {
        return std::nullopt;
    }
    out.scale = std::pow(u->scale, twice / 2.0);
    out.offset = u->offset;
    out.plain = twice == 2;
    for (std::size_t k = 0; k < out.twice.size(); ++k) {
        out.twice[k] = u->dimension[k] * twice / 2;
    }
    return out;
}

const char* how_units_are_written() {
    return "units are written like m, km, ft, m/s, kg m^2, deg/s or degC (the reference lists "
           "the symbols)";
}

} // namespace

const std::vector<UnitSymbol>& unit_symbols() {
    static const std::vector<UnitSymbol> symbols = make_symbols();
    return symbols;
}

std::optional<Unit> parse_unit(std::string_view text) {
    while (!text.empty() && text.front() == ' ') {
        text.remove_prefix(1);
    }
    while (!text.empty() && text.back() == ' ') {
        text.remove_suffix(1);
    }
    Unit out;
    if (text.empty() || text == "1") {
        return out;
    }
    int count = 0;
    double offset = 0.0;
    bool single = false;
    // Everything after a '/' up to the next one divides.
    const std::vector<std::string_view> parts = split_outside(text, '/');
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const std::vector<std::string_view> fs = factors(parts[i]);
        if (fs.empty()) {
            return std::nullopt;
        }
        const int sign = i == 0 ? 1 : -1;
        for (std::string_view f : fs) {
            if (f == "1") {
                continue;
            }
            const auto x = parse_factor(f);
            if (!x) {
                return std::nullopt;
            }
            out.scale = sign > 0 ? out.scale * x->scale : out.scale / x->scale;
            for (std::size_t k = 0; k < out.dimension.size(); ++k) {
                out.dimension[k] += sign * x->twice[k];
            }
            ++count;
            offset = x->offset;
            single = sign > 0 && x->plain;
        }
    }
    // A scale with another zero applies to a temperature on its own; in a product or a
    // quotient ("degC/s") the unit measures differences.
    if (count == 1 && single) {
        out.offset = offset;
    }
    return out;
}

Unit unit_of(std::string_view text) {
    if (const auto u = parse_unit(text)) {
        return *u;
    }
    throw Error("'" + std::string(text) + "' is not a unit Flukt knows; " +
                how_units_are_written());
}

std::string dimension_name(const Unit& unit) {
    struct Named {
        Dimension d;
        const char* name;
    };
    static const std::array<Named, 25> named{{
        {none, "pure number"},
        {length, "length"},
        {mass, "mass"},
        {time_, "time"},
        {temperature, "temperature"},
        {angle, "angle"},
        {dim(0, 0, 0, 1), "electric current"},
        {dim(1, 0, -1), "speed"},
        {dim(1, 0, -2), "acceleration"},
        {dim(0, 0, -1, 0, 0, 0, 0, 1), "angular rate"},
        {dim(0, 0, -2, 0, 0, 0, 0, 1), "angular acceleration"},
        {force, "force"},
        {pressure, "pressure"},
        {dim(2, 1, -2), "energy or moment"},
        {dim(2, 1, -3), "power"},
        {dim(2, 0, 0), "area"},
        {dim(3, 0, 0), "volume"},
        {dim(-3, 1, 0), "density"},
        {dim(0, 0, -1), "frequency"},
        {dim(0, 1, -1), "mass flow"},
        {dim(2, 1, 0), "moment of inertia"},
        {dim(2, 1, -1), "angular momentum"},
        {dim(2, 0, -2), "specific energy"},
        {dim(3, 0, -2), "gravitational parameter"},
        {dim(0, 1, -2, -1), "magnetic flux density"},
    }};
    for (const Named& n : named) {
        if (n.d == unit.dimension) {
            return n.name;
        }
    }
    static const std::array<const char*, 8> base{"m", "kg", "s", "A", "K", "mol", "cd", "rad"};
    std::string out;
    for (std::size_t k = 0; k < base.size(); ++k) {
        const int p = unit.dimension[k];
        if (p == 0) {
            continue;
        }
        out += (out.empty() ? "" : " ") + std::string(base[k]);
        if (p != 2) {
            out += "^" + power_text(p);
        }
    }
    return "quantity in " + out;
}

std::string si_unit(const Unit& unit) {
    // In the order Flukt writes them: "kg m^2/s", "rad/s^2".
    static const std::array<std::pair<int, const char*>, 8> order{
        {{1, "kg"}, {0, "m"}, {3, "A"}, {4, "K"}, {5, "mol"}, {6, "cd"}, {7, "rad"}, {2, "s"}}};
    std::string numerator;
    std::string denominator;
    for (const auto& [k, symbol] : order) {
        const int p = unit.dimension[static_cast<std::size_t>(k)];
        if (p == 0) {
            continue;
        }
        std::string& side = p > 0 ? numerator : denominator;
        side += (side.empty() ? "" : " ") + std::string(symbol);
        if (std::abs(p) != 2) {
            side += "^" + power_text(std::abs(p));
        }
    }
    if (denominator.empty()) {
        return numerator;
    }
    // Everything after the '/' divides: "kg/m s" is kg/(m s).
    return (numerator.empty() ? std::string("1") : numerator) + "/" + denominator;
}

Conversion conversion(std::string_view from, std::string_view to) {
    if (from == to) {
        return {};
    }
    const Unit a = unit_of(from);
    const Unit b = unit_of(to);
    if (!a.same_dimension(b)) {
        throw Error("'" + std::string(from) + "' is " + with_article(dimension_name(a)) +
                    " and '" + std::string(to) + "' " + with_article(dimension_name(b)) +
                    "; one cannot be converted to the other");
    }
    // x in `from` is x a.scale + a.offset in SI, which is (SI - b.offset) / b.scale in `to`.
    return {a.scale / b.scale, (a.offset - b.offset) / b.scale};
}

double convert(double value, std::string_view from, std::string_view to) {
    return conversion(from, to)(value);
}

bool has_unit(const json& value) {
    return value.is_object() && value.contains("value") && value.contains("unit");
}

json without_unit(const json& value, std::string_view target, const std::string& where,
                  const std::string& what) {
    if (!has_unit(value)) {
        return value;
    }
    check_keys(value, {"value", "unit"}, where);
    const std::string unit_where = join_path(where, "unit");
    const std::string given = get_string(value.at("unit"), unit_where);
    const std::string wanted = what.empty() ? std::string("the value here") : what;
    if (given == target) {
        // The variable's own unit, even one that is only a name: nothing to convert.
        const json& v = value.at("value");
        if (v.is_number() || (v.is_array() && !v.empty() &&
                              std::all_of(v.begin(), v.end(),
                                          [](const json& x) { return x.is_number(); }))) {
            return v;
        }
    }
    const auto from = parse_unit(given);
    if (!from) {
        throw ConfigError(unit_where, "'" + given + "' is not a unit Flukt knows; " +
                                          how_units_are_written());
    }
    const auto to = parse_unit(target);
    if (!to) {
        throw ConfigError(where, wanted + " is in '" + std::string(target) +
                                     "', which is not a unit Flukt knows, so a value with a "
                                     "unit cannot be converted to it");
    }
    if (!from->same_dimension(*to)) {
        const std::string in = to->dimension == none
                                   ? "has no unit (it is a pure number)"
                                   : "is " + with_article(dimension_name(*to)) + " (in " +
                                         std::string(target) + ")";
        throw ConfigError(unit_where,
                          "'" + given + "' is " + with_article(dimension_name(*from)) +
                              ", but " + wanted + " " + in);
    }
    const Conversion c{from->scale / to->scale, (from->offset - to->offset) / to->scale};
    const json& v = value.at("value");
    const std::string value_where = join_path(where, "value");
    if (v.is_number()) {
        return c(v.get<double>());
    }
    if (v.is_array() && !v.empty()) {
        json out = json::array();
        for (std::size_t i = 0; i < v.size(); ++i) {
            out.push_back(c(get_number(v[i], index_path(value_where, i))));
        }
        return out;
    }
    throw ConfigError(value_where,
                      "expected a number or a list of numbers, found " + describe_type(v));
}

double number_in(const json& value, std::string_view target, const std::string& where) {
    const json v = without_unit(value, target, where);
    if (!v.is_number()) {
        throw ConfigError(where, "expected a number, found " + describe_type(v));
    }
    return v.get<double>();
}

} // namespace flukt
