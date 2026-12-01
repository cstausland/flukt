#pragma once

// Shared by the linearization and the sensitivities: the state in its minimal form, with the
// attitude as three small rotations of the body about its own axes.

#include <flukt/math/quat.hpp>
#include <flukt/math/vec3.hpp>
#include <flukt/sim/model.hpp>

#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace flukt::analysis {

inline constexpr std::array<const char*, 3> rotation_names{"state.rotation.x", "state.rotation.y",
                                                           "state.rotation.z"};

/// One coordinate of the state in its minimal form.
struct Coordinate {
    std::string name;
    int entry = 0; ///< The state entry it belongs to.
    int index = 0; ///< Its value in the state vector; for a rotation, the quaternion's first.
    int axis = 0;  ///< For a rotation: about which body axis.
    bool rotation = false;
};

/// The coordinates of the whole state, in order. `integrated` receives the indices of those the
/// phase integrates (a held vehicle's position and velocity are prescribed, and left out).
inline std::vector<Coordinate> coordinates(const Model& m, const PhaseProgram& p,
                                           std::vector<std::size_t>* integrated) {
    std::vector<Coordinate> all;
    int k = 0;
    for (std::size_t i = 0; i < m.states.size(); ++i) {
        const StateEntry& s = m.states[i];
        const std::string& variable = m.vars[s.variable].name;
        const bool prescribed = p.motion == MotionKind::held &&
                                (variable == "state.position" || variable == "state.velocity");
        const bool moving = p.rate_offsets[i] >= 0 && !prescribed;
        const int count = k == m.attitude_index ? 3 : s.size;
        for (int c = 0; c < count; ++c) {
            if (moving && integrated != nullptr) {
                integrated->push_back(all.size());
            }
            if (k == m.attitude_index) {
                all.push_back(
                    {rotation_names[static_cast<std::size_t>(c)], static_cast<int>(i), k, c, true});
            } else {
                all.push_back(
                    {m.vars.name_of_slot(s.offset + c), static_cast<int>(i), k + c, 0, false});
            }
        }
        k += s.size;
    }
    return all;
}

inline double& at(Vec3& v, int k) {
    return k == 0 ? v.x : (k == 1 ? v.y : v.z);
}
inline double at(const Vec3& v, int k) {
    return k == 0 ? v.x : (k == 1 ? v.y : v.z);
}

/// The quaternion of the rotation vector theta (axis times angle).
inline Quat rotation_quaternion(const Vec3& theta) {
    const double angle = norm(theta);
    return angle > 0.0 ? from_axis_angle(theta / angle, angle) : Quat::identity();
}

/// The rotation vector (axis times angle, angle up to pi) of a unit quaternion.
inline Vec3 rotation_vector(Quat q) {
    if (q.w < 0.0) {
        q = q * -1.0;
    }
    const Vec3 u = q.vector_part();
    const double s = norm(u);
    if (s == 0.0) {
        return {};
    }
    const double angle = 2.0 * std::atan2(s, q.w);
    return (angle / s) * u;
}

/// The inverse of the right Jacobian of the rotation vector, times w: the rate of theta when
/// exp(theta) turns at w about its own axes.
inline Vec3 jr_inverse_times(const Vec3& theta, const Vec3& w) {
    const double a = norm(theta);
    const Vec3 tw = cross(theta, w);
    const double c = a > 1e-6 ? 1.0 / (a * a) - (1.0 + std::cos(a)) / (2.0 * a * std::sin(a))
                              : 1.0 / 12.0 + a * a / 720.0;
    return w + 0.5 * tw + c * cross(theta, tw);
}

/// The body's rotation relative to the integration frame (body axes), from the attitude
/// quaternion and its rate.
inline Vec3 body_rate(const Quat& q, const Quat& q_dot) {
    return 2.0 * (conjugate(q) * q_dot).vector_part();
}

/// The default perturbation sizes for a value: 1e-6 and 1e-3 of its size (or of 1, if smaller).
inline std::vector<double> default_steps(double value) {
    const double s = std::max(std::abs(value), 1.0);
    return {1e-6 * s, 1e-3 * s};
}

/// The derivative at 0 of a vector function f(delta), element by element. For each step h,
/// central differences with h and 2h, combined by Richardson's extrapolation, whose difference
/// estimates the error (|D(h) - D(2h)| / 3); per element, the result with the smallest estimate.
/// A small step loses small terms of a large sum to rounding (drag beside gravity), a large one
/// loses accuracy to curvature and to corners; the estimates choose between them.
template <class F>
void differentiate(F&& f, const std::vector<double>& steps, std::vector<double>& value,
                   std::vector<double>& error) {
    value.clear();
    error.clear();
    for (const double h : steps) {
        const std::vector<double> p1 = f(h), m1 = f(-h), p2 = f(2.0 * h), m2 = f(-2.0 * h);
        if (value.empty()) {
            value.assign(p1.size(), 0.0);
            error.assign(p1.size(), std::numeric_limits<double>::infinity());
        }
        for (std::size_t i = 0; i < p1.size(); ++i) {
            const double d1 = (p1[i] - m1[i]) / (2.0 * h);
            const double d2 = (p2[i] - m2[i]) / (4.0 * h);
            const double e = std::abs(d1 - d2) / 3.0;
            if (e < error[i]) {
                value[i] = d1 + (d1 - d2) / 3.0;
                error[i] = e;
            }
        }
    }
}

} // namespace flukt::analysis
