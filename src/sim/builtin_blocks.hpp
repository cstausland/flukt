#pragma once

// Blocks that are part of every simulation, not configurable models. They are split finely so
// that a simulation only pays for what it uses: the scheduler leaves out every block whose
// outputs nothing needs.

#include <flukt/core/block.hpp>
#include <flukt/core/variables.hpp>
#include <flukt/sim/frames.hpp>
#include <flukt/sim/model.hpp>

#include <memory>
#include <string>
#include <vector>

namespace flukt::detail {

/// The orientation of the body-fixed frame on a rotating body: frame.c_int_fixed in an inertial
/// integration frame, frame.c_inertial_fixed in a body-fixed one (where frame.c_int_fixed is
/// the identity, set as a constant); and, when the rotation is not constant (full Earth
/// orientation), frame.angular_velocity and frame.angular_acceleration.
std::unique_ptr<Block> make_orientation_block(const VariableTable& vars, const FrameSetup& frames);

/// frame.c_inertial_fixed in an inertial integration frame: a copy of frame.c_int_fixed.
std::unique_ptr<Block> make_inertial_matrix_block(const VariableTable& vars);

/// frame.rotation_angle on a rotating body.
std::unique_ptr<Block> make_rotation_angle_block(const VariableTable& vars,
                                                 const FrameSetup& frames);

/// inertial.position and inertial.velocity.
std::unique_ptr<Block> make_inertial_state_block(const VariableTable& vars,
                                                 const FrameSetup& frames);

/// body.lvlh_* and body.inertial_*: Euler angles relative to the local orbit frame (z towards
/// the centre, y against the orbit's angular momentum) and to the inertial frame.
std::unique_ptr<Block> make_attitude_angles_block(const VariableTable& vars,
                                                  const FrameSetup& frames);

/// geo.velocity_fixed: the surface-relative velocity in body-fixed components.
std::unique_ptr<Block> make_fixed_velocity_block(const VariableTable& vars);

/// time.mjd_*: the date in UTC, TAI, TT and UT1, or (with `tdb`) in TDB. Needs an epoch and
/// ERFA.
std::unique_ptr<Block> make_date_block(const VariableTable& vars, const FrameSetup& frames,
                                       bool tdb);

/// time.year, time.month, time.day, time.day_of_year and time.seconds_of_day: the UTC calendar
/// date and time of day. Needs an epoch; without ERFA, the run's seconds count as UTC seconds.
std::unique_ptr<Block> make_calendar_block(const VariableTable& vars, const FrameSetup& frames);

/// geo.position_fixed and geo.altitude, and on a round body geo.latitude and geo.longitude.
std::unique_ptr<Block> make_position_block(const VariableTable& vars, const FrameSetup& frames);

/// frame.c_int_ned at the vehicle, on a round body. With a flat Earth it is a constant.
std::unique_ptr<Block> make_local_frame_block(const VariableTable& vars);

/// geo.velocity_relative: velocity relative to the body's surface, integration frame.
std::unique_ptr<Block> make_relative_velocity_block(const VariableTable& vars,
                                                    const FrameSetup& frames);

/// geo.velocity_ned, geo.speed, geo.flight_path_angle and geo.heading.
std::unique_ptr<Block> make_flight_angles_block(const VariableTable& vars);

/// Air-relative velocity, airspeed, Mach number and dynamic pressure: aero.*. The velocities of
/// gusts and turbulence (integration frame) are added to the wind's.
std::unique_ptr<Block> make_air_data_block(const VariableTable& vars, const FrameSetup& frames,
                                           bool wind, const std::vector<VarRef>& gusts = {});

/// aero.angular_velocity: body.angular_velocity_earth less the rotation of the air in gusts and
/// turbulence (given in the integration frame).
std::unique_ptr<Block> make_air_rates_block(const VariableTable& vars,
                                            const std::vector<VarRef>& gusts);

/// How the body is oriented when only translation is integrated.
enum class AttitudeRule { air_velocity, earth_velocity, inertial_velocity, launch, command };

/// body.x_axis for three-degree-of-freedom motion: along the chosen velocity, or along the
/// launch direction (fixed to the body) when that velocity is zero or the rule says so.
std::unique_ptr<Block> make_body_axis_block(const VariableTable& vars, AttitudeRule rule);

/// body.c_int_body from body.x_axis, with no bank: y horizontal, z completing the frame.
std::unique_ptr<Block> make_body_frame_block(const VariableTable& vars);

/// motion.acceleration and motion.specific_force from the forces, gravity and frame terms.
/// `forces` are the force variables of the models active in the phase; `accelerations` the
/// gravitational accelerations of perturbation models (such as third bodies), added to gravity. On
/// a rail the motion relative to the central body is projected onto the launch direction, and the
/// body cannot slide backwards; when held, it moves with the central body.
std::unique_ptr<Block> make_eom_block(const VariableTable& vars, const FrameSetup& frames,
                                      const std::vector<VarRef>& forces, bool gravity,
                                      const std::vector<VarRef>& accelerations, MotionKind motion,
                                      const std::string& label);

/// body.c_int_body and body.x_axis from the attitude quaternion (six degrees of freedom).
std::unique_ptr<Block> make_quaternion_attitude_block(const VariableTable& vars);

/// body.angular_velocity_earth: the body's rotation relative to the central body.
std::unique_ptr<Block> make_earth_rate_block(const VariableTable& vars, const FrameSetup& frames);

/// body.yaw, body.pitch and body.roll relative to the local north-east-down frame.
std::unique_ptr<Block> make_euler_block(const VariableTable& vars);

/// aero.velocity_body, aero.alpha, aero.beta, aero.alpha_total and aero.roll_angle.
std::unique_ptr<Block> make_aero_angles_block(const VariableTable& vars);

/// geo.terrain_height and geo.height_above_terrain, from run.terrain.
std::unique_ptr<Block> make_terrain_block(const VariableTable& vars, const FrameSetup& frames);

/// aero.equivalent_airspeed and aero.calibrated_airspeed.
std::unique_ptr<Block> make_airspeeds_block(const VariableTable& vars);

/// aero.airspeed_rate, aero.alpha_rate, aero.beta_rate and aero.velocity_body_rate, from the
/// accelerations and the body's rotation (six degrees of freedom). The wind is taken as constant
/// relative to the ground.
std::unique_ptr<Block> make_aero_rates_block(const VariableTable& vars, const FrameSetup& frames);

/// aero.angular_acceleration, from the angular acceleration and the central body's rotation.
std::unique_ptr<Block> make_aero_angular_acceleration_block(const VariableTable& vars,
                                                            const FrameSetup& frames);

/// The Euler equations and the quaternion kinematics: motion.angular_acceleration,
/// motion.attitude_rate and motion.moment, from the moments of the models active in the phase,
/// and with `rotors` the angular momentum of the rotors' spin (vehicle.rotor_angular_momentum and
/// its rate).
std::unique_ptr<Block> make_rotation_block_6dof(const VariableTable& vars, const FrameSetup& frames,
                                                const std::vector<VarRef>& moments, bool rotors);

/// orbit.*: the osculating orbit about the central body.
std::unique_ptr<Block> make_orbit_block(const VariableTable& vars, const FrameSetup& frames);

/// launch.slant_range: the straight distance from the launch point.
std::unique_ptr<Block> make_launch_block(const VariableTable& vars);

/// launch.ground_range, or with `components` launch.downrange and launch.crossrange: the point
/// under the vehicle relative to the launch point, along the central body's ellipsoid.
std::unique_ptr<Block> make_ground_range_block(const VariableTable& vars,
                                               const FrameSetup& frames, bool components);

} // namespace flukt::detail
