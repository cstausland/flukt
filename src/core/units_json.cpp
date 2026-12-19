#include <flukt/core/units_json.hpp>

#include <flukt/core/error.hpp>

#include <algorithm>
#include <cstddef>

namespace flukt {

namespace {

/// "a" or "an", with the word (as units.cpp writes it).
std::string with_article(const std::string& word) {
    const bool vowel = !word.empty() && std::string_view("aeiou").find(word[0]) != std::string_view::npos;
    return (vowel ? "an " : "a ") + word;
}

/// The unit, or ConfigError located at `where` with unit_of's message.
Unit unit_at(const std::string& text, const std::string& where) {
    try {
        return unit_of(text);
    } catch (const Error& e) {
        throw ConfigError(where, e.what());
    }
}

} // namespace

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
    const Unit from = unit_at(given, unit_where);
    const auto to = parse_unit(target);
    if (!to) {
        throw ConfigError(where, wanted + " is in '" + std::string(target) +
                                     "', which is not a unit Flukt knows, so a value with a "
                                     "unit cannot be converted to it");
    }
    if (!from.same_dimension(*to)) {
        const std::string in = to->dimension == Unit{}.dimension
                                   ? "has no unit (it is a pure number)"
                                   : "is " + with_article(dimension_name(*to)) + " (in " +
                                         std::string(target) + ")";
        throw ConfigError(unit_where,
                          "'" + given + "' is " + with_article(dimension_name(from)) +
                              ", but " + wanted + " " + in);
    }
    const Conversion c{from.scale / to->scale, (from.offset - to->offset) / to->scale};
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
