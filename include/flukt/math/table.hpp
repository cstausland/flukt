#pragma once

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <type_traits>
#include <vector>

namespace flukt {

/// The values of a table's grid points, by their index in the order of Table::values(): a
/// callable that takes the index and gives a number.
template <class F>
concept TableValues = std::is_invocable_r_v<double, F&, std::size_t>;

/// What a table does when an input is outside the range of its axis.
enum class OutOfRange : std::uint8_t {
    error, ///< Report it. The simulation stops if it happens at an accepted point.
    clamp, ///< Use the value at the nearest end of the axis.
    linear ///< Extrapolate linearly from the first or last interval.
};

/// Parses "error", "clamp" or "linear". Returns false for anything else.
bool parse_out_of_range(std::string_view text, OutOfRange& mode) noexcept;

/// A table on a rectilinear grid of any dimension, with multilinear interpolation.
///
/// The data is immutable and can be shared. Lookups take a small cache, one int per axis, that
/// remembers the last interval used, so a lookup does not search when inputs change smoothly.
/// The cache belongs to the run state, not to the table.
class Table {
public:
    static constexpr int max_dimensions = 8;

    /// `axes`: the breakpoints of each axis, strictly increasing, at least two per axis.
    /// `values`: one value per grid point, with the last axis varying fastest.
    /// `modes`: what to do outside the range, one per axis.
    /// Throws std::invalid_argument with an explanation if the data is inconsistent.
    Table(std::vector<std::vector<double>> axes, std::vector<double> values,
          std::vector<OutOfRange> modes);

    int dimensions() const noexcept { return static_cast<int>(axes_.size()); }
    const std::vector<double>& axis(int i) const { return axes_[static_cast<std::size_t>(i)]; }
    OutOfRange mode(int i) const { return modes_[static_cast<std::size_t>(i)]; }
    const std::vector<double>& values() const noexcept { return values_; }

    /// Interpolates at `x`, one value per axis. `cache` holds one int per axis and may start at
    /// zero. If an input lies outside an axis whose mode is `error`, the input is clamped and
    /// `outside` is set to true; otherwise `outside` is left unchanged.
    double lookup(std::span<const double> x, std::span<int> cache, bool& outside) const noexcept {
        return interpolate(x, cache, outside, [this](std::size_t i) { return values_[i]; });
    }

    /// Like lookup, but the value at grid point i (in the order of values()) is value(i). Used
    /// for tables whose values are variables, such as the nodes of a pitch program.
    template <TableValues Value>
    double interpolate(std::span<const double> x, std::span<int> cache, bool& outside,
                       Value&& value) const noexcept;

    /// Like interpolate, and also the partial derivatives of the result with respect to each
    /// input, written to `gradient` (one per axis). Where an input is clamped at the end of its
    /// axis, its partial derivative is zero; with "linear" it continues the last interval's.
    template <TableValues Value>
    double interpolate_gradient(std::span<const double> x, std::span<int> cache, bool& outside,
                                Value&& value, std::span<double> gradient) const noexcept;

    /// Returns the first error-mode axis on which `x` lies outside the range, or -1.
    int first_outside(std::span<const double> x) const noexcept;

private:
    /// Finds the interval of `x` on `axis` and the fraction within it, starting from the
    /// cached interval. Applies the out-of-range mode.
    static void locate(const std::vector<double>& axis, double x, OutOfRange mode, int& interval,
                       double& fraction, bool& outside) noexcept {
        const double* a = axis.data();
        const int n = static_cast<int>(axis.size());
        int i = interval;
        if (i < 0 || i > n - 2) {
            i = 0;
        }
        if (!(x >= a[i] && x < a[i + 1])) {
            if (i + 2 < n && x >= a[i + 1] && x < a[i + 2]) {
                ++i;
            } else if (i > 0 && x >= a[i - 1] && x < a[i]) {
                --i;
            } else {
                i = static_cast<int>(std::upper_bound(a, a + n, x) - a) - 1;
                i = std::clamp(i, 0, n - 2);
            }
        }
        interval = i;
        double f = (x - a[i]) / (a[i + 1] - a[i]);
        if (f < 0.0 || f > 1.0) {
            switch (mode) {
            case OutOfRange::error:
                outside = true;
                f = std::clamp(f, 0.0, 1.0);
                break;
            case OutOfRange::clamp:
                f = std::clamp(f, 0.0, 1.0);
                break;
            case OutOfRange::linear:
                break;
            }
        }
        fraction = f;
    }

    std::vector<std::vector<double>> axes_;
    std::vector<double> values_;
    std::vector<OutOfRange> modes_;
    std::vector<int> strides_;
};

template <TableValues Value>
double Table::interpolate(std::span<const double> x, std::span<int> cache, bool& outside,
                          Value&& value) const noexcept {
    const int dims = dimensions();
    if (dims == 1) {
        double f;
        locate(axes_[0], x[0], modes_[0], cache[0], f, outside);
        const double v0 = value(static_cast<std::size_t>(cache[0]));
        const double v1 = value(static_cast<std::size_t>(cache[0] + 1));
        return v0 + f * (v1 - v0);
    }
    if (dims == 2) {
        double f0, f1;
        locate(axes_[0], x[0], modes_[0], cache[0], f0, outside);
        locate(axes_[1], x[1], modes_[1], cache[1], f1, outside);
        const std::size_t base = static_cast<std::size_t>(cache[0] * strides_[0] + cache[1]);
        const std::size_t stride = static_cast<std::size_t>(strides_[0]);
        const double v00 = value(base);
        const double v01 = value(base + 1);
        const double v10 = value(base + stride);
        const double v11 = value(base + stride + 1);
        const double low = v00 + f1 * (v01 - v00);
        const double high = v10 + f1 * (v11 - v10);
        return low + f0 * (high - low);
    }
    std::array<double, max_dimensions> f{};
    int base = 0;
    for (int d = 0; d < dims; ++d) {
        const auto ud = static_cast<std::size_t>(d);
        locate(axes_[ud], x[d], modes_[ud], cache[d], f[ud], outside);
        base += cache[d] * strides_[ud];
    }
    double sum = 0.0;
    const int corners = 1 << dims;
    for (int c = 0; c < corners; ++c) {
        double weight = 1.0;
        int index = base;
        for (int d = 0; d < dims; ++d) {
            const auto ud = static_cast<std::size_t>(d);
            if ((c >> (dims - 1 - d)) & 1) {
                weight *= f[ud];
                index += strides_[ud];
            } else {
                weight *= 1.0 - f[ud];
            }
        }
        sum += weight * value(static_cast<std::size_t>(index));
    }
    return sum;
}

template <TableValues Value>
double Table::interpolate_gradient(std::span<const double> x, std::span<int> cache, bool& outside,
                                   Value&& value, std::span<double> gradient) const noexcept {
    const int dims = dimensions();
    std::array<double, max_dimensions> f{};
    std::array<double, max_dimensions> scale{}; // d fraction / d input, zero where clamped
    int base = 0;
    for (int d = 0; d < dims; ++d) {
        const auto ud = static_cast<std::size_t>(d);
        const std::vector<double>& a = axes_[ud];
        locate(a, x[d], modes_[ud], cache[d], f[ud], outside);
        const auto i = static_cast<std::size_t>(cache[d]);
        const double width = a[i + 1] - a[i];
        const double raw = (x[d] - a[i]) / width;
        scale[ud] = raw == f[ud] ? 1.0 / width : 0.0;
        base += cache[d] * strides_[ud];
    }
    double sum = 0.0;
    for (int d = 0; d < dims; ++d) {
        gradient[d] = 0.0;
    }
    const int corners = 1 << dims;
    for (int c = 0; c < corners; ++c) {
        int index = base;
        for (int d = 0; d < dims; ++d) {
            if ((c >> (dims - 1 - d)) & 1) {
                index += strides_[static_cast<std::size_t>(d)];
            }
        }
        const double v = value(static_cast<std::size_t>(index));
        // The weight of this corner, and its derivative along each axis.
        double weight = 1.0;
        for (int d = 0; d < dims; ++d) {
            const auto ud = static_cast<std::size_t>(d);
            weight *= ((c >> (dims - 1 - d)) & 1) ? f[ud] : 1.0 - f[ud];
        }
        sum += weight * v;
        for (int d = 0; d < dims; ++d) {
            if (scale[static_cast<std::size_t>(d)] == 0.0) {
                continue;
            }
            double w = (c >> (dims - 1 - d)) & 1 ? 1.0 : -1.0;
            for (int e = 0; e < dims; ++e) {
                if (e != d) {
                    const auto ue = static_cast<std::size_t>(e);
                    w *= ((c >> (dims - 1 - e)) & 1) ? f[ue] : 1.0 - f[ue];
                }
            }
            gradient[d] += w * v * scale[static_cast<std::size_t>(d)];
        }
    }
    return sum;
}

} // namespace flukt
