#pragma once

#include <nlohmann/json.hpp>

#include <initializer_list>
#include <string>
#include <string_view>

namespace flukt {

using json = nlohmann::json;

/// Parses JSON text. Comments (// and /* */) are allowed. Throws ConfigError naming `source`
/// and the position if the text is not valid.
json parse_json(std::string_view text, const std::string& source);

/// Throws ConfigError if `object` has a key that is not in `allowed`, with a suggestion for
/// the closest allowed key.
void check_keys(const json& object, std::initializer_list<std::string_view> allowed,
                const std::string& where);

/// Extends a configuration path: join_path("setup.models", "drag") == "setup.models.drag".
std::string join_path(const std::string& where, std::string_view key);

/// Extends a configuration path with a list index: index_path("phases", 2) == "phases[2]".
std::string index_path(const std::string& where, std::size_t index);

/// Describes the type of a JSON value for messages, such as "a number" or "an object".
std::string describe_type(const json& value);

/// Reads a number, or throws ConfigError saying what was expected.
double get_number(const json& value, const std::string& where);

/// Reads a string, or throws ConfigError saying what was expected.
std::string get_string(const json& value, const std::string& where);

} // namespace flukt
