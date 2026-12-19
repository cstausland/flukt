#pragma once

// Units of measurement: the units Flukt reads in configurations ({"value": 35000, "unit": "ft"})
// and writes results in. Inside, every value is in the unit of its variable, which is SI.
//
// This header and src/core/units.cpp are a library of their own (flukt::units) that needs only
// the standard library and error_base.hpp, so that other programs can use Flukt's units without
// the rest of Flukt, or copy the three files unchanged. units_json.hpp reads values with
// units from configurations. Every function here may be called from several threads at once:
// the only state is constant tables made on first use, which nothing changes after.

#include <flukt/core/error_base.hpp> // flukt::Error, which unit_of and conversion throw

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

/// A unit: a value x in it is x * scale + offset in SI units of the dimension. The dimension
/// counts powers of metre, kilogram, second, ampere, kelvin, mole, candela and radian (kept
/// apart from pure numbers, so that degrees and radians are checked), each twice over, so that
/// the half powers of noise densities (per sqrt(Hz)) are whole numbers.
struct Unit {
    double scale = 1.0;
    double offset = 0.0; ///< Non-zero only for a temperature on a scale with another zero.
    std::array<int, 8> dimension{};

    [[nodiscard]] bool same_dimension(const Unit& other) const noexcept {
        return dimension == other.dimension;
    }
};

/// Reads a unit: symbols with SI prefixes ("km", "ms", "kN"), powers ("m^2", "s^-1", "m²",
/// "s^1.5"), square roots ("sqrt(Hz)"), products ("N m", "kg*m^2") and quotients ("m/s",
/// "kg m^2/s"; everything after a '/' up to the next '/' divides). "" and "1" are pure numbers.
/// Returns nothing for text that is not a unit Flukt knows.
[[nodiscard]] std::optional<Unit> parse_unit(std::string_view text);

/// The unit, or flukt::Error naming the unit and how units are written.
[[nodiscard]] Unit unit_of(std::string_view text);

/// What a dimension is called ("length", "speed", ...), or its SI base units ("kg m^2 s^-3").
[[nodiscard]] std::string dimension_name(const Unit& unit);

/// The SI unit of the unit's dimension, written as Flukt writes units: "m", "m/s^2", "kg m^2",
/// "rad/s", "K"; "" for a pure number.
[[nodiscard]] std::string si_unit(const Unit& unit);

/// `value` in `from` expressed in `to`. Throws flukt::Error if a unit is unknown or the two
/// differ in dimension.
[[nodiscard]] double convert(double value, std::string_view from, std::string_view to);

/// The factor and offset that take values in `from` to `to`: y = a x + b.
struct Conversion {
    double a = 1.0;
    double b = 0.0;
    [[nodiscard]] double operator()(double x) const noexcept { return a * x + b; }
    [[nodiscard]] bool identity() const noexcept { return a == 1.0 && b == 0.0; }
};
/// Throws flukt::Error if a unit is unknown or the two differ in dimension.
[[nodiscard]] Conversion conversion(std::string_view from, std::string_view to);

/// One symbol that units are made of, for the reference.
struct UnitSymbol {
    std::string symbol;
    std::string name;
    double scale;
    double offset;
    std::array<int, 8> dimension;
    bool prefixes; ///< Whether SI prefixes apply (km, mN, ...).
};
/// Every symbol Flukt knows, in the order of the reference.
[[nodiscard]] const std::vector<UnitSymbol>& unit_symbols();

} // namespace flukt
