#include <flukt/core/error.hpp>

#include <algorithm>
#include <utility>

namespace flukt {

namespace {

std::string compose(const std::string& where, const std::string& message) {
    return where.empty() ? message : where + ": " + message;
}

/// Levenshtein distance, case-sensitive.
std::size_t edit_distance(std::string_view a, std::string_view b) {
    std::vector<std::size_t> row(b.size() + 1);
    for (std::size_t j = 0; j <= b.size(); ++j) {
        row[j] = j;
    }
    for (std::size_t i = 1; i <= a.size(); ++i) {
        std::size_t diagonal = row[0];
        row[0] = i;
        for (std::size_t j = 1; j <= b.size(); ++j) {
            const std::size_t above = row[j];
            const std::size_t substitution = diagonal + (a[i - 1] == b[j - 1] ? 0 : 1);
            row[j] = std::min({row[j] + 1, row[j - 1] + 1, substitution});
            diagonal = above;
        }
    }
    return row[b.size()];
}

/// Names renamed in Flukt 0.4.0, before 1.0 (docs/design/format_review.md): an old name is
/// answered with the new one wherever the new one is allowed.
constexpr std::pair<std::string_view, std::string_view> renamed_names[] = {
    {"wind_from", "from_direction"},       // the turbulence model
    {"range_sd", "range_noise"},           // a group's radar
    {"azimuth_sd", "azimuth_noise"},       //
    {"elevation_sd", "elevation_noise"},   //
    {"range_rate_sd", "range_rate_noise"}, //
    {"center", "center_of_buoyancy"},      // the buoyancy model
};

/// The new name of a renamed `name`, if it is among the candidates; else empty.
std::string_view renamed_to(std::string_view name, const std::vector<std::string>& candidates) {
    for (const auto& [old_name, new_name] : renamed_names) {
        if (name == old_name &&
            std::find(candidates.begin(), candidates.end(), new_name) != candidates.end()) {
            return new_name;
        }
    }
    return {};
}

} // namespace

ConfigError::ConfigError(std::string where, std::string message)
    : Error(compose(where, message)), where_(std::move(where)), message_(std::move(message)) {}

std::string closest_match(std::string_view name, const std::vector<std::string>& candidates) {
    if (const std::string_view renamed = renamed_to(name, candidates); !renamed.empty()) {
        return std::string(renamed);
    }
    std::string best;
    std::size_t best_distance = static_cast<std::size_t>(-1);
    for (const std::string& c : candidates) {
        const std::size_t d = edit_distance(name, c);
        if (d < best_distance) {
            best_distance = d;
            best = c;
        }
    }
    // Accept up to a third of the name's length as typos, and at least two.
    const std::size_t limit = std::max<std::size_t>(2, name.size() / 3);
    return best_distance <= limit ? best : std::string{};
}

std::string did_you_mean(std::string_view name, const std::vector<std::string>& candidates) {
    if (const std::string_view renamed = renamed_to(name, candidates); !renamed.empty()) {
        return " Did you mean '" + std::string(renamed) + "'? It is called so since Flukt 0.4.0.";
    }
    const std::string match = closest_match(name, candidates);
    return match.empty() ? std::string{} : " Did you mean '" + match + "'?";
}

std::string suggestion_in(std::string_view message) {
    constexpr std::string_view opening = "Did you mean '";
    const std::size_t start = message.rfind(opening);
    if (start == std::string_view::npos) {
        return {};
    }
    const std::size_t first = start + opening.size();
    const std::size_t end = message.find("'?", first);
    return end == std::string_view::npos ? std::string{}
                                         : std::string(message.substr(first, end - first));
}

} // namespace flukt
