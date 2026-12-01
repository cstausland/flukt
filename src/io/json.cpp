#include <flukt/core/error.hpp>
#include <flukt/io/json.hpp>

#include <algorithm>
#include <vector>

namespace flukt {

json parse_json(std::string_view text, const std::string& source) {
    try {
        return json::parse(text.begin(), text.end(), nullptr, /*allow_exceptions=*/true,
                           /*ignore_comments=*/true);
    } catch (const json::parse_error& e) {
        // nlohmann's message names the line and column; strip its "[json.exception...]" prefix.
        std::string what = e.what();
        const std::size_t bracket = what.find("] ");
        if (bracket != std::string::npos) {
            what = what.substr(bracket + 2);
        }
        // The same line and column as a number pair, counted as nlohmann counts them: e.byte
        // characters were read (one more than the text at its end), and each '\n' read ends a
        // line.
        const std::size_t read = e.byte;
        const std::string_view seen = text.substr(0, std::min(read, text.size()));
        int line = 1;
        std::size_t line_start = 0;
        for (std::size_t i = 0; i < seen.size(); ++i) {
            if (seen[i] == '\n') {
                ++line;
                line_start = i + 1;
            }
        }
        throw JsonSyntaxError(source, "not valid JSON: " + what, line,
                              static_cast<int>(read - line_start));
    }
}

void check_keys(const json& object, std::initializer_list<std::string_view> allowed,
                const std::string& where) {
    for (const auto& item : object.items()) {
        bool found = false;
        for (std::string_view a : allowed) {
            if (item.key() == a) {
                found = true;
                break;
            }
        }
        if (!found) {
            std::vector<std::string> names(allowed.begin(), allowed.end());
            std::string list;
            for (const auto& n : names) {
                list += (list.empty() ? "" : ", ") + n;
            }
            throw ConfigError(where, "unknown key '" + item.key() + "'." +
                                         did_you_mean(item.key(), names) +
                                         " Allowed keys: " + list + ".");
        }
    }
}

std::string join_path(const std::string& where, std::string_view key) {
    return where.empty() ? std::string(key) : where + "." + std::string(key);
}

std::string index_path(const std::string& where, std::size_t index) {
    return where + "[" + std::to_string(index) + "]";
}

std::string describe_type(const json& value) {
    switch (value.type()) {
    case json::value_t::null:
        return "null";
    case json::value_t::boolean:
        return "true or false";
    case json::value_t::number_integer:
    case json::value_t::number_unsigned:
    case json::value_t::number_float:
        return "a number";
    case json::value_t::string:
        return "a string";
    case json::value_t::array:
        return "a list";
    case json::value_t::object:
        return "an object";
    default:
        return "an unsupported value";
    }
}

double get_number(const json& value, const std::string& where) {
    if (value.is_object() && value.contains("value") && value.contains("unit")) {
        throw ConfigError(where, "this setting takes a number without a unit, in the unit the "
                                 "reference gives");
    }
    if (!value.is_number()) {
        throw ConfigError(where, "expected a number, found " + describe_type(value));
    }
    return value.get<double>();
}

std::string get_string(const json& value, const std::string& where) {
    if (!value.is_string()) {
        throw ConfigError(where, "expected a string, found " + describe_type(value));
    }
    return value.get<std::string>();
}

} // namespace flukt
