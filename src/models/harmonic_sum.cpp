#include "harmonic_sum.hpp"

#include <algorithm>
#include <cmath>

namespace flukt::detail {

HarmonicSum::HarmonicSum(int degree, int order) : degree_(degree), order_(order) {
    const int top = degree_ + 1; // V and W are needed one degree higher
    const std::size_t size = harmonic_index(top + 1, 0);
    a_.assign(size, 0.0);
    b_.assign(size, 0.0);
    ka_.assign(size, 0.0);
    kb_.assign(size, 0.0);
    kc_.assign(size, 0.0);
    diag_.assign(static_cast<std::size_t>(top + 1), 0.0);
    for (int m = 1; m <= top; ++m) {
        diag_[static_cast<std::size_t>(m)] =
            m == 1 ? std::sqrt(3.0) : std::sqrt((2.0 * m + 1.0) / (2.0 * m));
    }
    for (int n = 0; n <= top; ++n) {
        for (int m = 0; m <= n; ++m) {
            const std::size_t k = harmonic_index(n, m);
            const double dn = n, dm = m;
            if (n >= m + 2) {
                a_[k] = std::sqrt((2 * dn + 1) * (2 * dn - 1) / ((dn - dm) * (dn + dm)));
                b_[k] = std::sqrt((2 * dn + 1) * (dn + dm - 1) * (dn - dm - 1) /
                                  ((2 * dn - 3) * (dn + dm) * (dn - dm)));
            } else if (n == m + 1) {
                a_[k] = std::sqrt(2 * dm + 3);
            }
            if (n <= degree_) {
                const double delta = m == 0 ? 1.0 : 0.0;
                ka_[k] = std::sqrt((2.0 - delta) * (2 * dn + 1) * (dn + dm + 2) * (dn + dm + 1) /
                                   (2.0 * (2 * dn + 3)));
                if (m > 0) {
                    const double delta1 = m == 1 ? 1.0 : 0.0;
                    kb_[k] = std::sqrt((dn - dm + 2) * (dn - dm + 1) * 2.0 * (2 * dn + 1) /
                                       ((2.0 - delta1) * (2 * dn + 3)));
                }
                kc_[k] = std::sqrt((dn - dm + 1) * (2 * dn + 1) * (dn + dm + 1) / (2 * dn + 3));
            }
        }
    }
}

Vec3 HarmonicSum::acceleration(const double* c_nm, const double* s_nm, const Vec3& r, double mu,
                               double radius, double* scratch) const noexcept {
    const std::size_t size = a_.size();
    double* vv = scratch;
    double* ww = scratch + size;
    const int top = degree_ + 1;
    const int mtop = std::min(order_ + 1, top);
    const double r2 = norm2(r);
    const double R = radius;
    const double x0 = R * r.x / r2, y0 = R * r.y / r2, z0 = R * r.z / r2;
    const double rho = R * R / r2;
    // V and W: zonal and tesseral terms by degree, sectoral terms along the diagonal.
    vv[0] = R / std::sqrt(r2);
    ww[0] = 0.0;
    for (int m = 0; m <= mtop; ++m) {
        const std::size_t mm = harmonic_index(m, m);
        if (m > 0) {
            const std::size_t prev = harmonic_index(m - 1, m - 1);
            const double f = diag_[static_cast<std::size_t>(m)];
            vv[mm] = f * (x0 * vv[prev] - y0 * ww[prev]);
            ww[mm] = f * (x0 * ww[prev] + y0 * vv[prev]);
        }
        if (m + 1 <= top) {
            const std::size_t k = harmonic_index(m + 1, m);
            vv[k] = a_[k] * z0 * vv[mm];
            ww[k] = a_[k] * z0 * ww[mm];
        }
        for (int n = m + 2; n <= top; ++n) {
            const std::size_t k = harmonic_index(n, m);
            const std::size_t k1 = harmonic_index(n - 1, m);
            const std::size_t k2 = harmonic_index(n - 2, m);
            vv[k] = a_[k] * z0 * vv[k1] - b_[k] * rho * vv[k2];
            ww[k] = a_[k] * z0 * ww[k1] - b_[k] * rho * ww[k2];
        }
    }
    double ax = 0.0, ay = 0.0, az = 0.0;
    for (int n = 0; n <= degree_; ++n) {
        for (int m = 0; m <= std::min(n, order_); ++m) {
            const std::size_t k = harmonic_index(n, m);
            const double cnm = c_nm[k], snm = s_nm[k];
            if (cnm == 0.0 && snm == 0.0) {
                continue;
            }
            const std::size_t up = harmonic_index(n + 1, m + 1);
            const std::size_t same = harmonic_index(n + 1, m);
            if (m == 0) {
                ax -= cnm * ka_[k] * vv[up];
                ay -= cnm * ka_[k] * ww[up];
            } else {
                const std::size_t down = harmonic_index(n + 1, m - 1);
                ax += 0.5 * (ka_[k] * (-cnm * vv[up] - snm * ww[up]) +
                             kb_[k] * (cnm * vv[down] + snm * ww[down]));
                ay += 0.5 * (ka_[k] * (-cnm * ww[up] + snm * vv[up]) +
                             kb_[k] * (-cnm * ww[down] + snm * vv[down]));
            }
            az += kc_[k] * (-cnm * vv[same] - snm * ww[same]);
        }
    }
    return Vec3{ax, ay, az} * (mu / (R * R));
}

} // namespace flukt::detail
