// Reaction and momentum wheels: a motor turns a rotor of the vehicle (vehicle.rotors), whose
// angular momentum the rotational equations of motion carry.

#include <flukt/core/error.hpp>
#include <flukt/models/registry.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace flukt {

namespace {

/// The wheel's speed below which its Coulomb friction fades in (rad/s): friction that jumped at
/// zero speed would stop the integrator at every reversal.
constexpr double friction_speed = 0.1;

/// The motor's torque, limited by its maximum and cut where the wheel is at its top speed, and
/// the bearing's friction, viscous and Coulomb: I dW/dt = T_motor - friction. What the motor and
/// the friction do to the wheel they undo to the body, through the rotor's angular momentum.
class ReactionWheelBlock final : public Block {
public:
    ReactionWheelBlock(const ModelContext& c, const std::string& rotor)
        : Block("model '" + c.name() + "'") {
        auto read = [&](const VarRef& r) {
            add_read(r);
            return r.offset;
        };
        auto write = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        speed_ = read(c.var(c.name() + ".speed"));
        inertia_ = read(c.var("vehicle." + rotor + ".inertia"));
        torque_ = read(c.param("torque"));
        viscous_ = read(c.param("viscous_friction"));
        coulomb_ = read(c.param("coulomb_friction"));
        if (c.is_set("max_torque")) {
            max_torque_ = read(c.param("max_torque"));
        }
        if (c.is_set("max_speed")) {
            max_speed_ = read(c.param("max_speed"));
        }
        acceleration_ = write("acceleration");
        motor_ = write("motor_torque");
        momentum_ = write("momentum");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double w = v[speed_];
        double t = v[torque_];
        if (max_torque_ >= 0) {
            t = std::clamp(t, -std::abs(v[max_torque_]), std::abs(v[max_torque_]));
        }
        if (max_speed_ >= 0 && std::abs(w) >= std::abs(v[max_speed_]) && t * w > 0.0) {
            t = 0.0;
        }
        const double friction =
            v[viscous_] * w + v[coulomb_] * std::tanh(w / friction_speed);
        v[motor_] = t;
        v[acceleration_] = (t - friction) / v[inertia_];
        v[momentum_] = v[inertia_] * w;
    }

private:
    int speed_, inertia_, torque_, viscous_, coulomb_, max_torque_ = -1, max_speed_ = -1;
    int acceleration_, motor_, momentum_;
};

class ReactionWheel final : public ModelType {
public:
    std::string type() const override { return "reaction_wheel"; }
    ModelRole role() const override { return ModelRole::other; }
    std::string description() const override {
        return "A reaction or momentum wheel: a motor turns one of the vehicle's rotors, whose "
               "speed is this model's state (give the rotor \"speed\": \"<this model>.speed\"); "
               "the torque that turns the wheel turns the vehicle the other way.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"torque", Shape::scalar, 0.0, "N m",
                 "The motor torque commanded, usually by a controller"},
                {"max_torque", Shape::scalar, nullptr, "N m", "The motor's largest torque"},
                {"max_speed", Shape::scalar, nullptr, "rad/s",
                 "The wheel's top speed, where the motor cannot drive it faster"},
                {"viscous_friction", Shape::scalar, 0.0, "N m s",
                 "Friction torque per rad/s of the wheel's speed"},
                {"coulomb_friction", Shape::scalar, 0.0, "N m",
                 "Friction torque that does not depend on the speed (fading in below 0.1 rad/s)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"rotor", nullptr, true, {},
                 "The rotor (vehicle.rotors) the wheel is, with its axis and inertia"},
                {"initial_speed", 0.0, false, {}, "The wheel's speed at the start, rad/s"}};
    }
    std::vector<StateSpec> states(const json& options, const std::string& where) const override {
        const json& initial = options.at("initial_speed");
        if (!initial.is_number()) {
            throw ConfigError(where + ".initial_speed", "expected a number, rad/s");
        }
        return {{"speed", "acceleration", initial.get<double>(), "rad/s",
                 "The wheel's speed relative to the body"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::scalar, "rad/s^2", "Rate of the wheel's speed"},
                {"motor_torque", Shape::scalar, "N m", "The motor's torque, within its limits"},
                {"momentum", Shape::scalar, "N m s", "The wheel's angular momentum about its axis"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& r = c.options().at("rotor");
        if (!r.is_string() || !c.has_var("vehicle." + r.get<std::string>() + ".inertia")) {
            throw ConfigError(c.where() + ".rotor",
                              "expected the name of a rotor under vehicle.rotors");
        }
        return std::make_unique<ReactionWheelBlock>(c, r.get<std::string>());
    }
};

} // namespace

void register_wheel_models(ModelRegistry& registry) {
    registry.add(std::make_shared<ReactionWheel>());
}

} // namespace flukt
