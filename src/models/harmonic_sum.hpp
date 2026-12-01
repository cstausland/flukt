// The acceleration of a spherical-harmonic gravity field, for the gravity model and for the
// changes that tides make to the field.
#pragma once

#include <flukt/math/vec3.hpp>

#include <cstddef>
#include <vector>

namespace flukt::detail {

/// The index of the coefficient of degree n and order m in triangular arrays.
constexpr std::size_t harmonic_index(int n, int m) noexcept {
    return static_cast<std::size_t>(n * (n + 1) / 2 + m);
}

/// Sums the acceleration of fully normalized coefficients up to a degree and order, with the
/// V and W recursion of Cunningham (Montenbruck and Gill, Satellite Orbits, section 3.2).
class HarmonicSum {
public:
    HarmonicSum(int degree, int order);

    int degree() const noexcept { return degree_; }
    int order() const noexcept { return order_; }
    /// The size of coefficient arrays (harmonic_index), up to one degree beyond the field.
    std::size_t size() const noexcept { return a_.size(); }
    /// Doubles of scratch memory acceleration() needs.
    std::size_t scratch_size() const noexcept { return 2 * a_.size(); }

    /// The acceleration in the body-fixed frame at r (body-fixed) of the coefficients c and s
    /// (arrays of size()), for a field of gravitational parameter mu and reference radius R.
    Vec3 acceleration(const double* c, const double* s, const Vec3& r, double mu, double radius,
                      double* scratch) const noexcept;

private:
    int degree_, order_;
    std::vector<double> a_, b_, ka_, kb_, kc_, diag_;
};

} // namespace flukt::detail
