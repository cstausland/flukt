// Models for control: actuators.

#include <flukt/core/error.hpp>
#include <flukt/models/registry.hpp>

#include <algorithm>
#include <cmath>

namespace flukt {

namespace {

int actuator_order(const json& options, const std::string& where) {
    const json& o = options.at("order");
    if (!o.is_number() || (o.get<double>() != 1.0 && o.get<double>() != 2.0)) {
        throw ConfigError(where + ".order", "expected 1 (a lag) or 2 (a second-order system)");
    }
    return o.get<double>() == 1.0 ? 1 : 2;
}

/// The position follows the command, which is first limited to [min, max]:
///   order 1: d(position)/dt = (command - position) / time_constant
///   order 2: d(velocity)/dt = w^2 (command - position) - 2 zeta w velocity
/// The rate of the position is limited to rate_limit: exactly for order 1, and for order 2 by
/// holding the velocity once it reaches the limit. For order 1 the position cannot leave its
/// limits; for order 2 only the command is limited (see docs/simplifications.md).
class ActuatorBlock final : public Block {
public:
    ActuatorBlock(const ModelContext& c, int order)
        : Block("model '" + c.name() + "'"), order_(order) {
        auto read = [&](const char* p) {
            const VarRef r = c.param(p);
            add_read(r);
            return r.offset;
        };
        command_ = read("command");
        const VarRef pos = c.var(c.name() + ".position");
        add_read(pos);
        position_ = pos.offset;
        if (order == 1) {
            time_constant_ = read("time_constant");
        } else {
            frequency_ = read("natural_frequency");
            damping_ = read("damping");
            const VarRef vel = c.var(c.name() + ".velocity");
            add_read(vel);
            velocity_ = vel.offset;
            out_acceleration_ = c.output("acceleration").offset;
            add_write(c.output("acceleration"));
        }
        if (c.is_set("rate_limit")) {
            rate_limit_ = read("rate_limit");
        }
        if (c.is_set("min")) {
            min_ = read("min");
        }
        if (c.is_set("max")) {
            max_ = read("max");
        }
        out_rate_ = c.output("rate").offset;
        add_write(c.output("rate"));
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        double u = v[command_];
        if (min_ >= 0) {
            u = std::max(u, v[min_]);
        }
        if (max_ >= 0) {
            u = std::min(u, v[max_]);
        }
        const double x = v[position_];
        const double limit = rate_limit_ >= 0 ? std::abs(v[rate_limit_]) : INFINITY;
        if (order_ == 1) {
            double r = (u - x) / v[time_constant_];
            r = std::min(std::max(r, -limit), limit);
            // The position stays within its limits.
            if ((max_ >= 0 && x >= v[max_] && r > 0.0) || (min_ >= 0 && x <= v[min_] && r < 0.0)) {
                r = 0.0;
            }
            v[out_rate_] = r;
        } else {
            const double w = v[frequency_];
            const double s = v[velocity_];
            double a = w * w * (u - x) - 2.0 * v[damping_] * w * s;
            if ((s >= limit && a > 0.0) || (s <= -limit && a < 0.0)) {
                a = 0.0;
            }
            v[out_rate_] = s;
            v[out_acceleration_] = a;
        }
    }

private:
    int order_;
    int command_ = -1, position_ = -1, velocity_ = -1;
    int time_constant_ = -1, frequency_ = -1, damping_ = -1;
    int rate_limit_ = -1, min_ = -1, max_ = -1;
    int out_rate_ = -1, out_acceleration_ = -1;
};

class Actuator final : public ModelType {
public:
    std::string type() const override { return "actuator"; }
    ModelRole role() const override { return ModelRole::other; }
    std::string description() const override {
        return "An actuator whose position follows a command, through a first-order lag or a "
               "second-order system, with optional limits on its rate and position.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"command", Shape::scalar, nullptr, "", "The commanded position"},
            {"time_constant", Shape::scalar, nullptr, "s", "Time constant of the lag (order 1)"},
            {"natural_frequency", Shape::scalar, nullptr, "rad/s", "Natural frequency (order 2)"},
            {"damping", Shape::scalar, nullptr, "", "Damping ratio (order 2)"},
            {"rate_limit", Shape::scalar, nullptr, "1/s",
             "Largest rate of the position (optional)"},
            {"min", Shape::scalar, nullptr, "", "Lowest position (optional)"},
            {"max", Shape::scalar, nullptr, "", "Highest position (optional)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"order", 1, false, {}, "1 for a first-order lag, 2 for a second-order system"},
                {"initial", 0.0, false, {}, "The position at the start"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {
            {"rate", Shape::scalar, "1/s", "Rate of change of the position"},
            {"acceleration", Shape::scalar, "1/s^2", "Rate of change of the velocity (order 2)"}};
    }
    std::vector<StateSpec> states(const json& options, const std::string& where) const override {
        const int order = actuator_order(options, where);
        const json& initial = options.at("initial");
        if (!initial.is_number()) {
            throw ConfigError(where + ".initial", "expected a number");
        }
        std::vector<StateSpec> out{
            {"position", "rate", initial.get<double>(), "", "Position of the actuator"}};
        if (order == 2) {
            out.push_back(
                {"velocity", "acceleration", 0.0, "1/s", "Rate of the position (order 2)"});
        }
        return out;
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<ActuatorBlock>(c, actuator_order(c.options(), c.where()));
    }
};

// ---------------------------------------------------------------------------------------------
// PID controller

/// A discrete PID controller. Each run, with e = setpoint - measurement and dt the time since
/// its previous run:
///   integral += ki e dt
///   output = feedforward + kp e + integral - kd (measurement - previous measurement) / dt
/// limited to [min, max]. The derivative acts on the measurement, so that a step in the
/// setpoint gives no kick. While the output is limited, the integral does not grow further in
/// that direction (anti-windup). On its first run dt is zero: no integral and no derivative.
/// Until its measurement is first a number, as a sensor's before its first sample, it waits:
/// its runs change nothing.
class Pid final : public Controller {
public:
    explicit Pid(const ControllerSetup& s)
        : measurement_(s.param("measurement")), setpoint_(s.param("setpoint")), kp_(s.param("kp")),
          ki_(s.param("ki")), kd_(s.param("kd")), feedforward_(s.param("feedforward")),
          output_(s.assigned("output")), integral_(s.memory("integral")),
          previous_measurement_(s.memory("previous_measurement")),
          previous_time_(s.memory("previous_time")) {
        if (s.is_set("min")) {
            min_ = s.param("min");
            has_min_ = true;
        }
        if (s.is_set("max")) {
            max_ = s.param("max");
            has_max_ = true;
        }
    }

    double run(ActionContext& c) const override {
        const double t = c.time();
        const double y = c.get(measurement_);
        const double previous_time = c.get(previous_time_);
        if (std::isnan(y) && std::isnan(previous_time)) {
            return std::nan("");
        }
        const double e = c.get(setpoint_) - y;
        const double dt = std::isnan(previous_time) ? 0.0 : t - previous_time;
        const double integral = c.get(integral_);
        const double step = c.get(ki_) * e * dt;
        double next_integral = integral + step;
        const double derivative =
            dt > 0.0 ? -c.get(kd_) * (y - c.get(previous_measurement_)) / dt : 0.0;
        double u = c.get(feedforward_) + c.get(kp_) * e + next_integral + derivative;
        if (has_max_ && u > c.get(max_)) {
            u = c.get(max_);
            if (step > 0.0) {
                next_integral = integral;
            }
        }
        if (has_min_ && u < c.get(min_)) {
            u = c.get(min_);
            if (step < 0.0) {
                next_integral = integral;
            }
        }
        c.set(output_, u);
        c.set(integral_, next_integral);
        c.set(previous_measurement_, y);
        c.set(previous_time_, t);
        return std::nan("");
    }

private:
    VarRef measurement_, setpoint_, kp_, ki_, kd_, feedforward_, output_;
    VarRef integral_, previous_measurement_, previous_time_;
    VarRef min_, max_;
    bool has_min_ = false, has_max_ = false;
};

class PidType final : public ControllerType {
public:
    std::string type() const override { return "pid"; }
    std::string description() const override {
        return "A discrete PID controller with output limits and anti-windup; the derivative "
               "acts on the measurement.";
    }
    std::vector<ParamSpec> parameters() const override {
        return {{"measurement", Shape::scalar, nullptr, "", "The value to control"},
                {"setpoint", Shape::scalar, 0.0, "", "The value it should have"},
                {"kp", Shape::scalar, 0.0, "", "Proportional gain"},
                {"ki", Shape::scalar, 0.0, "1/s", "Integral gain"},
                {"kd", Shape::scalar, 0.0, "s", "Derivative gain"},
                {"feedforward", Shape::scalar, 0.0, "", "Added to the output"},
                {"min", Shape::scalar, nullptr, "", "Lowest output (optional)"},
                {"max", Shape::scalar, nullptr, "", "Highest output (optional)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"output", nullptr, true, {}, "the stored variable that receives the output"}};
    }
    std::vector<MemorySpec> memory() const override {
        const double none = std::nan("");
        return {{"integral", 0.0, "", "The integral term"},
                {"previous_measurement", none, "", "The measurement at the previous run"},
                {"previous_time", none, "s", "The time of the previous run"}};
    }
    std::unique_ptr<Controller> create(const ControllerSetup& s) const override {
        return std::make_unique<Pid>(s);
    }
};

} // namespace

void register_control_models(ModelRegistry& r) {
    r.add(std::make_shared<Actuator>());
    r.add(std::make_shared<PidType>());
}

} // namespace flukt
