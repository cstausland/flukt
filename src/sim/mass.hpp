#pragma once

// The vehicle's mass properties from its parts, and the terms of the equations of motion that a
// changing mass adds: jet damping, the rate of change of inertia, and the Coriolis force of the
// flow inside the vehicle.

#include <flukt/core/block.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/vec3.hpp>

#include <string>
#include <vector>

namespace flukt::detail {

/// One part of the vehicle (vehicle.parts.<name>).
struct PartSpec {
    enum class Shape {
        general,         ///< Centre of mass and inertia given as definitions.
        cylinder,        ///< Solid cylinder of fixed size whose density changes with its mass.
        hollow_cylinder, ///< Propellant grain burning from its bore outwards, ends inhibited.
        tank,            ///< Liquid in a cylindrical tank, draining towards one end.
    };
    std::string name;
    Shape shape = Shape::general;
    double radius = 0.0;   ///< cylinder and tank; outer radius of the hollow cylinder.
    double length = 0.0;   ///< cylinder and hollow cylinder; the tank's length (0: unknown).
    double density = 0.0;  ///< hollow cylinder and tank.
    Vec3 position{};       ///< Centre (cylinders) or the end the liquid settles at (tank).
    Vec3 axis{1, 0, 0};    ///< Unit vector along the shape; for the tank, away from that end.
    // Value slots.
    int mass = -1;
    int mass_rate = -1;
    int center_of_mass = -1;      ///< Written for shapes, read for general parts.
    int inertia = -1;             ///< About the part's own centre of mass.
    int center_of_mass_rate = -1; ///< General parts only.
    int inertia_rate = -1;        ///< General parts only.
};

/// The centre of mass, the inertia about it, and their rates for a shaped part of mass m whose
/// mass changes at m_rate.
struct PartProperties {
    Vec3 center_of_mass{};
    Vec3 center_of_mass_rate{};
    Mat3 inertia{};
    Mat3 inertia_rate{};
};
PartProperties shaped_part(const PartSpec& part, double m, double m_rate) noexcept;

/// The vehicle's mass, centre of mass and inertia (about the centre of mass) from its parts.
class PartsBlock final : public Block {
public:
    PartsBlock(const VariableTable& vars, std::vector<PartSpec> parts);
    void evaluate(EvalContext& ctx) const override;

private:
    std::vector<PartSpec> parts_;
    int mass_, cm_, inertia_;
};

/// The rates of the vehicle's centre of mass and inertia, from its parts.
class PartsRatesBlock final : public Block {
public:
    PartsRatesBlock(const VariableTable& vars, std::vector<PartSpec> parts);
    void evaluate(EvalContext& ctx) const override;

private:
    std::vector<PartSpec> parts_;
    int cm_rate_, inertia_rate_;
};

/// The angular momentum of the rotors' spin relative to the body (vehicle.rotors), body frame:
/// h = sum I W a/|a| for rotors with polar inertia I, speed W and spin axis a, and the rate of
/// its body-frame components from the rates of I, W and a. Writes
/// vehicle.rotor_angular_momentum and vehicle.rotor_angular_momentum_rate.
class RotorsBlock final : public Block {
public:
    /// The rotors present in the phase, by name.
    RotorsBlock(const VariableTable& vars, const std::vector<std::string>& rotors);
    void evaluate(EvalContext& ctx) const override;

private:
    struct Slots {
        int axis, axis_rate, inertia, inertia_rate, speed, speed_rate;
    };
    std::vector<Slots> rotors_;
    int h_, h_rate_;
};

/// vehicle.<rotor>.advance_ratio: J = V / (n D), with V the air's speed along the rotor's axis
/// at its hub (or at the centre of mass, without a position) and n its turns per second.
class AdvanceRatioBlock final : public Block {
public:
    AdvanceRatioBlock(const VariableTable& vars, const std::string& rotor, bool position);
    void evaluate(EvalContext& ctx) const override;

private:
    int axis_, speed_, diameter_, position_ = -1, cg_ = -1, vb_, w_ = -1, out_;
};

/// A nozzle through which mass leaves: a thrust model with a position and a mass flow.
struct NozzleSlots {
    VarRef mass_flow;
    VarRef position;
    VarRef direction; ///< Not valid: along the body x axis.
    VarRef exit_area; ///< Not valid: a point.
};

/// The terms of a changing mass in six degrees of freedom (body frame, about the centre of
/// mass), for nozzles at positions r_n with mass flows mdot_n, s_n = r_n - c:
///   force  = -2 sum mdot_n (w x s_n)                        (Coriolis force of the flow)
///   moment = -dI/dt w                                        (changing inertia)
///            - sum mdot_n [s_n x (w x s_n) + E_n w]          (jet damping)
///            + sum mdot_n (s_n x dc/dt)                      (centre of mass moving)
/// where E_n w = (a_n^2 / 4)(w + (u_n . w) u_n) spreads the flow over a circular exit of radius
/// a_n facing along u_n. The force is written in the integration frame.
class VariableMassBlock final : public Block {
public:
    VariableMassBlock(const VariableTable& vars, std::vector<NozzleSlots> nozzles);
    void evaluate(EvalContext& ctx) const override;

private:
    std::vector<NozzleSlots> nozzles_;
    int w_, c_body_, cm_, cm_rate_, inertia_rate_, force_, moment_;
};

} // namespace flukt::detail
