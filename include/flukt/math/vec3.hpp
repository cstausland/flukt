#pragma once

#include <cmath>
#include <span>

namespace flukt {

/// A 3-vector of doubles. The frame its components refer to is not part of the type; it is
/// given by the variable or function name (see docs/conventions.md).
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    /// Reads three consecutive doubles.
    static constexpr Vec3 load(const double* p) { return {p[0], p[1], p[2]}; }
    /// The first three values of a span (checked in builds with bounds checks).
    static constexpr Vec3 load(std::span<const double> p) { return {p[0], p[1], p[2]}; }
    /// Writes three consecutive doubles.
    constexpr void store(double* p) const {
        p[0] = x;
        p[1] = y;
        p[2] = z;
    }
    /// Writes the three values to the start of a span.
    constexpr void store(std::span<double> p) const {
        p[0] = x;
        p[1] = y;
        p[2] = z;
    }

    constexpr double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
    constexpr double& operator[](int i) { return i == 0 ? x : (i == 1 ? y : z); }

    constexpr Vec3& operator+=(const Vec3& b) {
        x += b.x;
        y += b.y;
        z += b.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& b) {
        x -= b.x;
        y -= b.y;
        z -= b.z;
        return *this;
    }
    constexpr Vec3& operator*=(double s) {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }
    constexpr Vec3& operator/=(double s) {
        x /= s;
        y /= s;
        z /= s;
        return *this;
    }
};

constexpr Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
constexpr Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
constexpr Vec3 operator-(const Vec3& a) {
    return {-a.x, -a.y, -a.z};
}
constexpr Vec3 operator*(const Vec3& a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}
constexpr Vec3 operator*(double s, const Vec3& a) {
    return {a.x * s, a.y * s, a.z * s};
}
constexpr Vec3 operator/(const Vec3& a, double s) {
    return {a.x / s, a.y / s, a.z / s};
}
constexpr bool operator==(const Vec3& a, const Vec3& b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

constexpr double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

constexpr double norm2(const Vec3& a) {
    return dot(a, a);
}

inline double norm(const Vec3& a) {
    return std::sqrt(dot(a, a));
}

/// The unit vector along `a`. A zero vector gives `fallback`.
inline Vec3 normalized(const Vec3& a, const Vec3& fallback = {}) {
    const double n = norm(a);
    return n > 0.0 ? a / n : fallback;
}

} // namespace flukt
