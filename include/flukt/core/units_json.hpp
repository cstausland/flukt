#pragma once

// Values with units in configurations: {"value": 35000, "unit": "ft"} (units.md). The units
// themselves are in units.hpp.

#include <flukt/core/units.hpp>
#include <flukt/io/json.hpp>

#include <string>
#include <string_view>

namespace flukt {

/// True for a value with a unit: an object {"value": ..., "unit": "..."}.
[[nodiscard]] bool has_unit(const json& value);

/// A value with a unit ({"value": number or list of numbers, "unit": "ft"}) in `target`, the
/// unit the value is wanted in: a number, or a list of numbers. Any other value is returned as
/// it is. Throws ConfigError, located at `where`, if the value is malformed, a unit is unknown,
/// or the dimensions differ. `what` names what wants the value, for messages ("'vehicle.mass'").
[[nodiscard]] json without_unit(const json& value, std::string_view target,
                                const std::string& where, const std::string& what = "");

/// A number from the configuration in `target` units: a plain number, or a value with a unit.
/// Throws ConfigError as without_unit does, or if the value is not a number.
[[nodiscard]] double number_in(const json& value, std::string_view target,
                               const std::string& where);

} // namespace flukt
