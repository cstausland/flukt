// Propellers: thrust and torque from coefficients against the advance ratio.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

#include <cmath>
#include <numbers>

namespace flukt {

namespace {

constexpr double pi = std::numbers::pi;

/// A propeller on a rotor of the vehicle (vehicle.rotors), which gives its axis, speed,
/// diameter and hub. With n its turns per second, D its diameter and rho the air's density:
///   thrust T = C_T rho n^2 D^4 along the axis, power P = C_P rho n^3 D^5,
/// and the air's torque on it P / (2 pi n), against its turning.
class PropellerBlock final : public Block {
public:
    PropellerBlock(const ModelContext& c, const std::string& rotor)
        : Block("model '" + c.name() + "'") {
        auto read = [&](const std::string& name) {
            const VarRef r = c.var(name);
            add_read(r);
            return r.offset;
        };
        auto output = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        const std::string base = "vehicle." + rotor;
        ct_ = read(c.name() + ".thrust_coefficient");
        cp_ = read(c.name() + ".power_coefficient");
        axis_ = read(base + ".axis");
        speed_ = read(base + ".speed");
        diameter_ = read(base + ".diameter");
        position_ = read(base + ".position");
        j_ = read(base + ".advance_ratio");
        cg_ = read("vehicle.center_of_mass");
        rho_ = read("atmosphere.density");
        c_int_body_ = read("body.c_int_body");
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
        thrust_ = output("thrust");
        torque_ = output("torque");
        power_ = output("power");
        efficiency_ = output("efficiency");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 axis = normalized(Vec3::load(v.subspan(axis_)));
        const double speed = v[speed_];
        const double n = std::abs(speed) / (2.0 * pi);
        const double d = v[diameter_];
        const double rho = v[rho_];
        const double ct = v[ct_], cp = v[cp_];
        const double thrust = ct * rho * n * n * d * d * d * d;
        const double power = cp * rho * n * n * n * d * d * d * d * d;
        const double torque = n > 0.0 ? power / (2.0 * pi * n) : 0.0;
        const Vec3 f = axis * thrust;
        // The air turns the propeller back against its rotation; the shaft passes that on.
        const Vec3 q = axis * (-std::copysign(torque, speed));
        const Vec3 arm = Vec3::load(v.subspan(position_)) - Vec3::load(v.subspan(cg_));
        f.store(v.subspan(force_body_));
        (Mat3::load(v.subspan(c_int_body_)) * f).store(v.subspan(force_));
        (cross(arm, f) + q).store(v.subspan(moment_));
        v[thrust_] = thrust;
        v[torque_] = torque;
        v[power_] = power;
        v[efficiency_] = cp > 0.0 ? v[j_] * ct / cp : 0.0;
    }

private:
    int ct_, cp_, axis_, speed_, diameter_, position_, j_, cg_, rho_, c_int_body_;
    int force_, force_body_, moment_, thrust_, torque_, power_, efficiency_;
};

class Propeller final : public ModelType {
public:
    std::string type() const override { return "propeller"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "A propeller on one of the vehicle's rotors: thrust and power coefficients, "
               "usually tables of the rotor's advance ratio, give the thrust along its axis and "
               "the air's torque against its turning.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"thrust_coefficient", Shape::scalar, nullptr, "",
                 "C_T = T / (rho n^2 D^4), usually a table of vehicle.<rotor>.advance_ratio "
                 "(and of the blade pitch, for a variable-pitch propeller)"},
                {"power_coefficient", Shape::scalar, nullptr, "",
                 "C_P = P / (rho n^3 D^5), likewise"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"rotor", nullptr, true, {},
                 "The rotor (vehicle.rotors) the propeller turns on, with its \"diameter\" and "
                 "\"position\" (the hub); the propeller pulls along its axis"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Thrust, integration frame"},
                {"force_body", Shape::vec3, "N", "Thrust, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Moment of the thrust and of the air's torque on the propeller about the "
                 "centre of mass, body frame"},
                {"thrust", Shape::scalar, "N", "Thrust along the rotor's axis"},
                {"torque", Shape::scalar, "N m",
                 "The air's torque on the propeller, against its turning: what the engine must "
                 "give to hold its speed"},
                {"power", Shape::scalar, "W", "Power the propeller takes from the shaft"},
                {"efficiency", Shape::scalar, "", "J C_T / C_P"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& r = c.options().at("rotor");
        if (!r.is_string()) {
            throw ConfigError(c.where() + ".rotor", "expected the name of a rotor");
        }
        const std::string rotor = r.get<std::string>();
        if (!c.has_var("vehicle." + rotor + ".speed")) {
            throw ConfigError(c.where() + ".rotor",
                              "there is no rotor '" + rotor + "' under vehicle.rotors");
        }
        if (!c.has_var("vehicle." + rotor + ".diameter") ||
            !c.has_var("vehicle." + rotor + ".position")) {
            throw ConfigError(c.where() + ".rotor",
                              "rotor '" + rotor + "' needs its \"diameter\" and its \"position\" "
                              "(the hub) for a propeller");
        }
        return std::make_unique<PropellerBlock>(c, rotor);
    }
};

} // namespace

void register_propeller_models(ModelRegistry& registry) {
    registry.add(std::make_shared<Propeller>());
}

} // namespace flukt
