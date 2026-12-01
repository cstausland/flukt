#pragma once

#include <flukt/math/mat3.hpp>
#include <flukt/math/vec3.hpp>

#include <algorithm>
#include <cmath>
#include <span>

namespace flukt {

/// A quaternion, scalar first: q = w + x i + y j + z k, with the Hamilton product (i j = k).
///
/// An attitude quaternion `q_ab` describes the orientation of frame b relative to frame a. It
/// maps components in frame b to components in frame a, exactly like the matrix c_ab:
///   v_a = q_ab * v_b * conj(q_ab),   to_matrix(q_ab) == c_ab,   q_ac = q_ab * q_bc.
/// See docs/conventions.md.
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    static constexpr Quat identity() { return {1, 0, 0, 0}; }

    /// Reads four consecutive doubles (w, x, y, z).
    static constexpr Quat load(const double* p) { return {p[0], p[1], p[2], p[3]}; }
    /// The first four values of a span (w, x, y, z).
    static constexpr Quat load(std::span<const double> p) { return {p[0], p[1], p[2], p[3]}; }
    /// Writes four consecutive doubles (w, x, y, z).
    constexpr void store(double* p) const {
        p[0] = w;
        p[1] = x;
        p[2] = y;
        p[3] = z;
    }
    /// Writes the four values (w, x, y, z) to the start of a span.
    constexpr void store(std::span<double> p) const {
        p[0] = w;
        p[1] = x;
        p[2] = y;
        p[3] = z;
    }

    constexpr Vec3 vector_part() const { return {x, y, z}; }
};

/// The Hamilton product a * b.
constexpr Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

constexpr Quat operator*(const Quat& q, double s) {
    return {q.w * s, q.x * s, q.y * s, q.z * s};
}
constexpr Quat operator+(const Quat& a, const Quat& b) {
    return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z};
}

constexpr Quat conjugate(const Quat& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

constexpr double norm2(const Quat& q) {
    return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
}

inline double norm(const Quat& q) {
    return std::sqrt(norm2(q));
}

inline Quat normalized(const Quat& q) {
    const double n = norm(q);
    return n > 0.0 ? q * (1.0 / n) : Quat::identity();
}

/// The quaternion for a right-handed rotation by `angle` about the unit vector `axis`.
inline Quat from_axis_angle(const Vec3& axis, double angle) {
    const double s = std::sin(0.5 * angle);
    return {std::cos(0.5 * angle), axis.x * s, axis.y * s, axis.z * s};
}

/// The direction cosine matrix of an attitude quaternion: to_matrix(q_ab) == c_ab.
/// The quaternion must be normalized.
constexpr Mat3 to_matrix(const Quat& q) {
    const double ww = q.w * q.w, xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
    const double xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
    const double wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    return {ww + xx - yy - zz, 2.0 * (xy - wz),   2.0 * (xz + wy),
            2.0 * (xy + wz),   ww - xx + yy - zz, 2.0 * (yz - wx),
            2.0 * (xz - wy),   2.0 * (yz + wx),   ww - xx - yy + zz};
}

/// The attitude quaternion of a direction cosine matrix: from_matrix(c_ab) == q_ab, with a
/// non-negative scalar part. The matrix must be a proper rotation.
inline Quat from_matrix(const Mat3& c) {
    // Shepperd's method: pick the largest of the four squared components for accuracy.
    const double t0 = c(0, 0) + c(1, 1) + c(2, 2);
    const double t1 = c(0, 0) - c(1, 1) - c(2, 2);
    const double t2 = -c(0, 0) + c(1, 1) - c(2, 2);
    const double t3 = -c(0, 0) - c(1, 1) + c(2, 2);
    Quat q;
    if (t0 >= t1 && t0 >= t2 && t0 >= t3) {
        const double s = 2.0 * std::sqrt(1.0 + t0);
        q = {0.25 * s, (c(2, 1) - c(1, 2)) / s, (c(0, 2) - c(2, 0)) / s, (c(1, 0) - c(0, 1)) / s};
    } else if (t1 >= t2 && t1 >= t3) {
        const double s = 2.0 * std::sqrt(1.0 + t1);
        q = {(c(2, 1) - c(1, 2)) / s, 0.25 * s, (c(0, 1) + c(1, 0)) / s, (c(0, 2) + c(2, 0)) / s};
    } else if (t2 >= t3) {
        const double s = 2.0 * std::sqrt(1.0 + t2);
        q = {(c(0, 2) - c(2, 0)) / s, (c(0, 1) + c(1, 0)) / s, 0.25 * s, (c(1, 2) + c(2, 1)) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 + t3);
        q = {(c(1, 0) - c(0, 1)) / s, (c(0, 2) + c(2, 0)) / s, (c(1, 2) + c(2, 1)) / s, 0.25 * s};
    }
    if (q.w < 0.0) {
        q = q * -1.0;
    }
    return normalized(q);
}

/// Maps components in frame b to frame a with q_ab: returns v_a for v_b.
constexpr Vec3 rotate(const Quat& q, const Vec3& v) {
    // v + 2 w (u x v) + 2 u x (u x v), with u the vector part.
    const Vec3 u = q.vector_part();
    const Vec3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}

/// The time derivative of q_ab, where `omega_b` is the angular velocity of frame b relative to
/// frame a, in frame b components: dq_ab/dt = 0.5 * q_ab * (0, omega_b).
constexpr Quat derivative(const Quat& q, const Vec3& omega_b) {
    return q * Quat{0.0, 0.5 * omega_b.x, 0.5 * omega_b.y, 0.5 * omega_b.z};
}

/// Yaw, pitch and roll angles, in radians, of the 3-2-1 rotation sequence.
struct EulerAngles {
    double yaw = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
};

/// The attitude q_nb of a body frame b relative to a reference frame n (usually north-east-down)
/// from 3-2-1 Euler angles: first yaw about z, then pitch about the new y, then roll about the
/// new x. Equivalently c_bn = R1(roll) R2(pitch) R3(yaw).
inline Quat from_euler(const EulerAngles& e) {
    const double cy = std::cos(0.5 * e.yaw), sy = std::sin(0.5 * e.yaw);
    const double cp = std::cos(0.5 * e.pitch), sp = std::sin(0.5 * e.pitch);
    const double cr = std::cos(0.5 * e.roll), sr = std::sin(0.5 * e.roll);
    return {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy};
}

/// The 3-2-1 Euler angles of a direction cosine matrix c_nb. Pitch is in [-pi/2, pi/2]; yaw and
/// roll are in (-pi, pi]. At pitch = +-pi/2 the split between yaw and roll is arbitrary.
inline EulerAngles to_euler(const Mat3& c_nb) {
    EulerAngles e;
    e.pitch = std::asin(std::clamp(-c_nb(2, 0), -1.0, 1.0));
    e.roll = std::atan2(c_nb(2, 1), c_nb(2, 2));
    e.yaw = std::atan2(c_nb(1, 0), c_nb(0, 0));
    return e;
}

/// The 3-2-1 Euler angles of an attitude quaternion q_nb.
inline EulerAngles to_euler(const Quat& q_nb) {
    return to_euler(to_matrix(q_nb));
}

} // namespace flukt
