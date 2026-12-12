#pragma once

// The initial state, computed from the configuration's "initial_state" when a run starts, so
// that its numbers can be expressions of stored variables (for Monte Carlo runs and
// optimisers).

#include <flukt/core/variables.hpp>
#include <flukt/io/json.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/math/vec3.hpp>
#include <flukt/sim/frames.hpp>

#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace flukt::detail {

struct InitialState {
    Vec3 position;         ///< integration frame
    Vec3 velocity;         ///< integration frame
    Vec3 position_fixed;   ///< body-fixed frame
    Vec3 direction_fixed;  ///< launch direction, body-fixed frame
    Vec3 launch_fixed;     ///< launch point, body-fixed frame
    double launch_azimuth; ///< direction of the downrange line at the launch point
    Quat attitude;         ///< q_int_body
    Vec3 angular_velocity; ///< inertial, body frame
};

/// Gives the value of a number in the configuration: a number, a value with a unit (converted
/// to `unit`, the unit the initial state takes there), or an expression of stored variables.
/// `where` identifies the place, uniquely.
using NumberSource =
    std::function<double(const json& value, const std::string& where, std::string_view unit)>;

/// Computes the initial state from setup.initial_state. Throws ConfigError for mistakes.
InitialState compute_initial_state(const json& spec, const FrameSetup& frames,
                                   const NumberSource& number);

/// The slots and values of the variables that hold an initial state: state.position,
/// state.velocity, state.attitude, state.angular_velocity, and the launch point, direction and
/// azimuth.
std::vector<std::pair<int, double>> initial_state_values(const InitialState& s,
                                                         const VariableTable& vars);

} // namespace flukt::detail
