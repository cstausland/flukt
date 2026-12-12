#pragma once

#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace flukt {

/// Base class of all exceptions thrown by Flukt.
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// A problem in the configuration, found during setup.
///
/// `where()` is the place in the configuration, written as a path such as
/// "setup.models.drag.cd". It is empty when no single place is to blame.
class ConfigError : public Error {
public:
    ConfigError(std::string where, std::string message);

    const std::string& where() const noexcept { return where_; }
    const std::string& message() const noexcept { return message_; }

private:
    std::string where_;
    std::string message_;
};

/// Text that is not valid JSON (with comments), with the line and column where reading stopped,
/// as the message gives them: lines counted from 1, columns from 1 within the line.
class JsonSyntaxError : public ConfigError {
public:
    JsonSyntaxError(std::string where, std::string message, int line, int column)
        : ConfigError(std::move(where), std::move(message)), line_(line), column_(column) {}

    int line() const noexcept { return line_; }
    int column() const noexcept { return column_; }

private:
    int line_;
    int column_;
};

/// Something in a configuration or a run that is allowed but probably not what was meant. Unlike
/// a ConfigError it stops nothing. `docs/writing_configurations.md` lists the kinds.
struct Warning {
    std::string code;    ///< The kind, a stable name such as "angle_in_degrees".
    std::string where;   ///< The place in the configuration, as ConfigError::where(), or empty.
    std::string message; ///< What was found, and what to do about it.

    bool operator==(const Warning&) const = default;
};

/// Returns the candidate closest to `name`, or an empty string if none is close enough to be a
/// likely typo; for a name renamed before 1.0, its new name. Used for "did you mean"
/// suggestions.
std::string closest_match(std::string_view name, const std::vector<std::string>& candidates);

/// Returns " Did you mean 'x'?" for the closest candidate (saying so when `name` was renamed),
/// or an empty string.
std::string did_you_mean(std::string_view name, const std::vector<std::string>& candidates);

/// The name that a message's "Did you mean 'x'?" (from did_you_mean) proposes, or an empty
/// string if the message proposes none.
std::string suggestion_in(std::string_view message);

} // namespace flukt
