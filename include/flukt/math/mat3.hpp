#pragma once

#include <flukt/math/vec3.hpp>

#include <array>
#include <cmath>
#include <span>

namespace flukt {

/// A 3x3 matrix of doubles, stored row by row.
///
/// Used mostly as a direction cosine matrix. The name `c_ab` means the matrix that maps the
/// components of a vector in frame b to its components in frame a: v_a = c_ab * v_b.
/// Then c_ac = c_ab * c_bc and c_ba = transpose(c_ab). See docs/conventions.md.
struct Mat3 {
    std::array<double, 9> m{};

    constexpr Mat3() = default;
    constexpr Mat3(double m00, double m01, double m02, double m10, double m11, double m12,
                   double m20, double m21, double m22)
        : m{m00, m01, m02, m10, m11, m12, m20, m21, m22} {}

    static constexpr Mat3 identity() { return {1, 0, 0, 0, 1, 0, 0, 0, 1}; }

    static constexpr Mat3 from_rows(const Vec3& r0, const Vec3& r1, const Vec3& r2) {
        return {r0.x, r0.y, r0.z, r1.x, r1.y, r1.z, r2.x, r2.y, r2.z};
    }
    static constexpr Mat3 from_columns(const Vec3& c0, const Vec3& c1, const Vec3& c2) {
        return {c0.x, c1.x, c2.x, c0.y, c1.y, c2.y, c0.z, c1.z, c2.z};
    }

    /// Reads nine consecutive doubles, row by row.
    static constexpr Mat3 load(const double* p) {
        return {p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8]};
    }
    /// The first nine values of a span, row by row.
    static constexpr Mat3 load(std::span<const double> p) {
        return {p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8]};
    }
    /// Writes nine consecutive doubles, row by row.
    constexpr void store(double* p) const {
        for (int i = 0; i < 9; ++i) {
            p[i] = m[static_cast<std::size_t>(i)];
        }
    }
    /// Writes the nine values, row by row, to the start of a span.
    constexpr void store(std::span<double> p) const {
        for (std::size_t i = 0; i < 9; ++i) {
            p[i] = m[i];
        }
    }

    constexpr double operator()(int row, int col) const {
        return m[static_cast<std::size_t>(3 * row + col)];
    }
    constexpr double& operator()(int row, int col) {
        return m[static_cast<std::size_t>(3 * row + col)];
    }

    constexpr Vec3 row(int i) const { return {(*this)(i, 0), (*this)(i, 1), (*this)(i, 2)}; }
    constexpr Vec3 column(int j) const { return {(*this)(0, j), (*this)(1, j), (*this)(2, j)}; }
};

constexpr Mat3 transpose(const Mat3& a) {
    return {a(0, 0), a(1, 0), a(2, 0), a(0, 1), a(1, 1), a(2, 1), a(0, 2), a(1, 2), a(2, 2)};
}

constexpr Vec3 operator*(const Mat3& a, const Vec3& v) {
    return {a(0, 0) * v.x + a(0, 1) * v.y + a(0, 2) * v.z,
            a(1, 0) * v.x + a(1, 1) * v.y + a(1, 2) * v.z,
            a(2, 0) * v.x + a(2, 1) * v.y + a(2, 2) * v.z};
}

constexpr Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r(i, j) = a(i, 0) * b(0, j) + a(i, 1) * b(1, j) + a(i, 2) * b(2, j);
        }
    }
    return r;
}

constexpr Mat3 operator+(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (std::size_t i = 0; i < 9; ++i) {
        r.m[i] = a.m[i] + b.m[i];
    }
    return r;
}

constexpr Mat3 operator*(const Mat3& a, double s) {
    Mat3 r;
    for (std::size_t i = 0; i < 9; ++i) {
        r.m[i] = a.m[i] * s;
    }
    return r;
}

/// Multiplies by the transpose without forming it: transpose(a) * v.
constexpr Vec3 transpose_times(const Mat3& a, const Vec3& v) {
    return {a(0, 0) * v.x + a(1, 0) * v.y + a(2, 0) * v.z,
            a(0, 1) * v.x + a(1, 1) * v.y + a(2, 1) * v.z,
            a(0, 2) * v.x + a(1, 2) * v.y + a(2, 2) * v.z};
}

constexpr double determinant(const Mat3& a) {
    return a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) -
           a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0)) +
           a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0));
}

/// The inverse of a matrix. The matrix must not be singular.
inline Mat3 inverse(const Mat3& a) {
    const double det = determinant(a);
    const double k = 1.0 / det;
    return {
        (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1)) * k, (a(0, 2) * a(2, 1) - a(0, 1) * a(2, 2)) * k,
        (a(0, 1) * a(1, 2) - a(0, 2) * a(1, 1)) * k, (a(1, 2) * a(2, 0) - a(1, 0) * a(2, 2)) * k,
        (a(0, 0) * a(2, 2) - a(0, 2) * a(2, 0)) * k, (a(0, 2) * a(1, 0) - a(0, 0) * a(1, 2)) * k,
        (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0)) * k, (a(0, 1) * a(2, 0) - a(0, 0) * a(2, 1)) * k,
        (a(0, 0) * a(1, 1) - a(0, 1) * a(1, 0)) * k};
}

/// Frame rotations. Each returns c_ba, the matrix that maps components in frame a to
/// components in frame b, where frame b is frame a rotated by `angle` (right-handed) about the
/// named axis. These are the classic R1, R2 and R3 of aerospace texts.
inline Mat3 frame_rotation_x(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {1, 0, 0, 0, c, s, 0, -s, c};
}
inline Mat3 frame_rotation_y(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {c, 0, -s, 0, 1, 0, s, 0, c};
}
inline Mat3 frame_rotation_z(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {c, s, 0, -s, c, 0, 0, 0, 1};
}

/// The matrix of the cross product: skew(a) * b == cross(a, b).
constexpr Mat3 skew(const Vec3& a) {
    return {0, -a.z, a.y, a.z, 0, -a.x, -a.y, a.x, 0};
}

} // namespace flukt
