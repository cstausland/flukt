#include <flukt/math/table.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace flukt {

bool parse_out_of_range(std::string_view text, OutOfRange& mode) noexcept {
    if (text == "error") {
        mode = OutOfRange::error;
    } else if (text == "clamp") {
        mode = OutOfRange::clamp;
    } else if (text == "linear") {
        mode = OutOfRange::linear;
    } else {
        return false;
    }
    return true;
}

Table::Table(std::vector<std::vector<double>> axes, std::vector<double> values,
             std::vector<OutOfRange> modes)
    : axes_(std::move(axes)), values_(std::move(values)), modes_(std::move(modes)) {
    if (axes_.empty()) {
        throw std::invalid_argument("a table needs at least one axis");
    }
    if (axes_.size() > static_cast<std::size_t>(max_dimensions)) {
        throw std::invalid_argument("a table can have at most " + std::to_string(max_dimensions) +
                                    " axes, this one has " + std::to_string(axes_.size()));
    }
    if (modes_.size() != axes_.size()) {
        throw std::invalid_argument("a table needs one out-of-range mode per axis");
    }
    std::size_t expected = 1;
    for (std::size_t a = 0; a < axes_.size(); ++a) {
        const auto& axis = axes_[a];
        if (axis.size() < 2) {
            throw std::invalid_argument("axis " + std::to_string(a + 1) +
                                        " needs at least two breakpoints");
        }
        for (std::size_t i = 0; i < axis.size(); ++i) {
            if (!std::isfinite(axis[i])) {
                throw std::invalid_argument("axis " + std::to_string(a + 1) +
                                            " has a breakpoint that is not a finite number");
            }
            if (i > 0 && !(axis[i] > axis[i - 1])) {
                throw std::invalid_argument("axis " + std::to_string(a + 1) +
                                            " must be strictly increasing, but breakpoint " +
                                            std::to_string(i + 1) +
                                            " is not larger than the one before");
            }
        }
        expected *= axis.size();
    }
    if (values_.size() != expected) {
        throw std::invalid_argument("the table has " + std::to_string(values_.size()) +
                                    " values, but its axes describe " + std::to_string(expected) +
                                    " grid points");
    }
    strides_.assign(axes_.size(), 1);
    for (std::size_t a = axes_.size() - 1; a > 0; --a) {
        strides_[a - 1] = strides_[a] * static_cast<int>(axes_[a].size());
    }
}

int Table::first_outside(std::span<const double> x) const noexcept {
    for (int d = 0; d < dimensions(); ++d) {
        const auto ud = static_cast<std::size_t>(d);
        if (modes_[ud] == OutOfRange::error &&
            (x[d] < axes_[ud].front() || x[d] > axes_[ud].back())) {
            return d;
        }
    }
    return -1;
}

} // namespace flukt
