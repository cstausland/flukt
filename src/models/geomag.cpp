#include "geomag_data.hpp"

#include <flukt/models/geomag.hpp>

#include <algorithm>
#include <array>
#include <cmath>

namespace flukt {

namespace {

constexpr int max_degree = 13;
constexpr std::size_t max_terms = (max_degree + 1) * (max_degree + 2) / 2;
constexpr double reference_radius = 6371200.0; // m, both models

const geomag::ModelData& data(GeomagModel model) noexcept {
    return model == GeomagModel::igrf14 ? geomag::igrf14() : geomag::wmm2025();
}

constexpr std::size_t index(int n, int m) noexcept {
    return static_cast<std::size_t>(n * (n + 1) / 2 + m);
}

} // namespace

std::string_view geomag_name(GeomagModel model) noexcept {
    return data(model).name;
}

double geomag_valid_from(GeomagModel model) noexcept {
    return data(model).valid_from;
}

double geomag_valid_to(GeomagModel model) noexcept {
    return data(model).valid_to;
}

double decimal_year(int year, double day_of_year) noexcept {
    const bool leap = (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
    return year + (day_of_year - 1.0) / (leap ? 366.0 : 365.0);
}

Vec3 geomagnetic_field(GeomagModel model, double year, const Vec3& fixed) noexcept {
    const geomag::ModelData& d = data(model);
    const int degree = d.degree;
    const std::size_t terms = index(degree, degree) + 1;
    // The coefficients at the date: between epochs linear, after the last the secular
    // variation, before the first the first epoch's.
    std::array<double, max_terms> g{}, h{};
    const int last = d.epoch_count - 1;
    if (year >= d.epochs[last] || d.epoch_count == 1) {
        const double dt = year - d.epochs[last];
        for (std::size_t k = 0; k < terms; ++k) {
            g[k] = d.g[static_cast<std::size_t>(last) * terms + k] + d.sv_g[k] * dt;
            h[k] = d.h[static_cast<std::size_t>(last) * terms + k] + d.sv_h[k] * dt;
        }
    } else {
        int i = 0;
        while (i + 1 < last && year >= d.epochs[i + 1]) {
            ++i;
        }
        const double f = std::clamp((year - d.epochs[i]) / (d.epochs[i + 1] - d.epochs[i]), 0.0, 1.0);
        const std::size_t a = static_cast<std::size_t>(i) * terms;
        const std::size_t b = a + terms;
        for (std::size_t k = 0; k < terms; ++k) {
            g[k] = d.g[a + k] + f * (d.g[b + k] - d.g[a + k]);
            h[k] = d.h[a + k] + f * (d.h[b + k] - d.h[a + k]);
        }
    }

    // Geocentric spherical coordinates; at the poles, a hair away from them.
    const double r = norm(fixed);
    const double rho = std::hypot(fixed.x, fixed.y);
    const double lon = std::atan2(fixed.y, fixed.x);
    double ct = fixed.z / r;
    double st = rho / r;
    if (st < 1e-10) {
        st = 1e-10;
        ct = std::copysign(std::sqrt(1.0 - st * st), ct);
    }

    // Schmidt semi-normalised associated Legendre functions and their derivatives in theta.
    std::array<double, max_terms> p{}, dp{};
    p[0] = 1.0;
    for (int n = 1; n <= degree; ++n) {
        for (int m = 0; m <= n; ++m) {
            const std::size_t k = index(n, m);
            if (n == m) {
                if (n == 1) {
                    p[k] = st;
                    dp[k] = ct;
                } else {
                    const double f = std::sqrt((2.0 * n - 1.0) / (2.0 * n));
                    const std::size_t q = index(n - 1, n - 1);
                    p[k] = f * st * p[q];
                    dp[k] = f * (ct * p[q] + st * dp[q]);
                }
            } else {
                const std::size_t q1 = index(n - 1, m);
                const double back = n >= 2 && m <= n - 2
                                        ? std::sqrt(double((n - 1) * (n - 1) - m * m))
                                        : 0.0;
                const double p2 = back > 0.0 ? p[index(n - 2, m)] : 0.0;
                const double dp2 = back > 0.0 ? dp[index(n - 2, m)] : 0.0;
                const double scale = 1.0 / std::sqrt(double(n * n - m * m));
                p[k] = ((2.0 * n - 1.0) * ct * p[q1] - back * p2) * scale;
                dp[k] = ((2.0 * n - 1.0) * (ct * dp[q1] - st * p[q1]) - back * dp2) * scale;
            }
        }
    }

    // The field's radial, colatitude and longitude components, nT.
    std::array<double, max_degree + 1> cm{}, sm{};
    for (int m = 0; m <= degree; ++m) {
        cm[static_cast<std::size_t>(m)] = std::cos(m * lon);
        sm[static_cast<std::size_t>(m)] = std::sin(m * lon);
    }
    const double ratio = reference_radius / r;
    double power = ratio * ratio; // (a / r)^(n + 2), starting at n = 0
    double br = 0.0, bt = 0.0, bp = 0.0;
    for (int n = 1; n <= degree; ++n) {
        power *= ratio;
        for (int m = 0; m <= n; ++m) {
            const std::size_t k = index(n, m);
            const auto um = static_cast<std::size_t>(m);
            const double gc = g[k] * cm[um] + h[k] * sm[um];
            const double gs = -g[k] * sm[um] + h[k] * cm[um];
            br += power * (n + 1) * gc * p[k];
            bt -= power * gc * dp[k];
            bp -= power * m * gs * p[k] / st;
        }
    }

    // North, east and down at the point (geocentric), into Earth-fixed components, in tesla.
    const double cl = std::cos(lon), sl = std::sin(lon);
    const Vec3 north{-ct * cl, -ct * sl, st};
    const Vec3 east{-sl, cl, 0.0};
    const Vec3 down{-st * cl, -st * sl, -ct};
    return (north * -bt + east * bp + down * -br) * 1e-9;
}

} // namespace flukt
