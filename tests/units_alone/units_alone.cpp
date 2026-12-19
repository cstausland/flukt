// Flukt's units on their own (flukt::units), as other programs may copy them: this program
// and src/core/units.cpp are built with only units.hpp and error_base.hpp on the include path
// (tests/CMakeLists.txt), so the build fails if the units come to need more of Flukt.

#include <flukt/core/units.hpp>

#include <cmath>
#include <cstdio>
#include <string>
#include <string_view>

namespace {

int failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "units_alone: %s\n", what);
        ++failures;
    }
}

/// The message of the flukt::Error that `f` throws, or "" if it throws none.
template <typename F>
std::string error_of(F f) {
    try {
        f();
    } catch (const flukt::Error& e) {
        return e.what();
    }
    return "";
}

} // namespace

int main() {
    check(std::abs(flukt::convert(1.0, "ft", "m") - 0.3048) < 1e-15, "1 ft is 0.3048 m");
    check(std::abs(flukt::convert(0.0, "degC", "K") - 273.15) < 1e-12, "0 degC is 273.15 K");
    check(flukt::conversion("km/h", "m/s").a == 1000.0 / 3600.0, "km/h to m/s");
    check(flukt::si_unit(flukt::unit_of("kN m")) == "kg m^2/s^2", "the SI unit of kN m");
    check(flukt::dimension_name(flukt::unit_of("kt")) == "speed", "a knot is a speed");
    const auto root = flukt::parse_unit("sqrt(Hz)");
    check(root && root->dimension[2] == -1, "sqrt(Hz) is s^-0.5");
    check(!flukt::parse_unit("furlong"), "furlong is not a unit");
    check(!flukt::unit_symbols().empty(), "the symbols");
    check(error_of([] { (void)flukt::unit_of("furlong"); })
              .starts_with("'furlong' is not a unit Flukt knows; "),
          "the message of an unknown unit");
    check(error_of([] { (void)flukt::conversion("m", "s"); }) ==
              "'m' is a length and 's' a time; one cannot be converted to the other",
          "the message of two dimensions");
    if (failures == 0) {
        std::puts("units_alone: the units work on their own");
    }
    return failures == 0 ? 0 : 1;
}
