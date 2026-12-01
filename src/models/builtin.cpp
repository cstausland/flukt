// The built-in model types.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/physics.hpp>
#include <flukt/models/registry.hpp>

#include <cmath>

namespace flukt {

namespace {

// ---------------------------------------------------------------------------------------------
// Gravity

class ConstantGravityBlock final : public Block {
public:
    explicit ConstantGravityBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), g_(c.param("g").offset),
          c_int_ned_(c.var("frame.c_int_ned").offset), out_(c.output("acceleration").offset) {
        add_read(c.param("g"));
        add_read(c.var("frame.c_int_ned"));
        add_write(c.output("acceleration"));
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<const double> v = ctx.values;
        const Mat3 c = Mat3::load(v.subspan(c_int_ned_));
        (v[g_] * c.column(2)).store(ctx.values.subspan(out_));
    }

private:
    int g_, c_int_ned_, out_;
};

class ConstantGravity final : public ModelType {
public:
    std::string type() const override { return "constant"; }
    ModelRole role() const override { return ModelRole::gravity; }
    std::string description() const override {
        return "Constant gravity along the local vertical.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        return {
            {"g", Shape::scalar, f.body.surface_gravity, "m/s^2", "Gravitational acceleration"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Gravitational acceleration, integration frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<ConstantGravityBlock>(c);
    }
};

class PointMassGravityBlock final : public Block {
public:
    explicit PointMassGravityBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), mu_(c.param("mu").offset),
          r_(c.var("state.position").offset), out_(c.output("acceleration").offset) {
        add_read(c.param("mu"));
        add_read(c.var("state.position"));
        add_write(c.output("acceleration"));
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<const double> v = ctx.values;
        gravity_point_mass(Vec3::load(v.subspan(r_)), v[mu_]).store(ctx.values.subspan(out_));
    }

private:
    int mu_, r_, out_;
};

class J2GravityBlock final : public Block {
public:
    explicit J2GravityBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), mu_(c.param("mu").offset), j2_(c.param("j2").offset),
          radius_(c.param("radius").offset), r_(c.var("state.position").offset),
          out_(c.output("acceleration").offset) {
        add_read(c.param("mu"));
        add_read(c.param("j2"));
        add_read(c.param("radius"));
        add_read(c.var("state.position"));
        add_write(c.output("acceleration"));
        // In an inertial frame whose z axis is not the Earth's (frozen and full Earth
        // orientation), the figure axis is the body-fixed z axis.
        const FrameSetup& f = c.frames();
        if (f.frame == IntegrationFrame::inertial &&
            f.orientation_mode() != OrientationMode::simple) {
            c_int_fixed_ = c.var("frame.c_int_fixed").offset;
            add_read(c.var("frame.c_int_fixed"));
        }
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<const double> v = ctx.values;
        if (c_int_fixed_ >= 0) {
            const Mat3 c = Mat3::load(v.subspan(c_int_fixed_));
            gravity_j2(Vec3::load(v.subspan(r_)), v[mu_], v[j2_], v[radius_], c.column(2))
                .store(ctx.values.subspan(out_));
            return;
        }
        gravity_j2(Vec3::load(v.subspan(r_)), v[mu_], v[j2_], v[radius_]).store(ctx.values.subspan(out_));
    }

private:
    int mu_, j2_, radius_, r_, out_;
    int c_int_fixed_ = -1;
};

void require_round(const FrameSetup& f, const std::string& where, const std::string& what) {
    if (f.flat()) {
        throw ConfigError(where, what + " needs a round central body; with a flat Earth use "
                                        "\"type\": \"constant\"");
    }
}

class PointMassGravity final : public ModelType {
public:
    std::string type() const override { return "point_mass"; }
    ModelRole role() const override { return ModelRole::gravity; }
    std::string description() const override {
        return "Gravity of a point mass at the centre of the central body.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        return {{"mu", Shape::scalar, f.body.mu, "m^3/s^2", "Gravitational parameter"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Gravitational acceleration, integration frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_round(f, where, "point-mass gravity");
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<PointMassGravityBlock>(c);
    }
};

class J2Gravity final : public ModelType {
public:
    std::string type() const override { return "j2"; }
    ModelRole role() const override { return ModelRole::gravity; }
    std::string description() const override {
        return "Gravity with the J2 term of the central body's flattening.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        return {{"mu", Shape::scalar, f.body.mu, "m^3/s^2", "Gravitational parameter"},
                {"j2", Shape::scalar, std::isfinite(f.body.j2) ? json(f.body.j2) : json(), "",
                 "Second zonal harmonic (no default for bodies other than the Earth)"},
                {"radius", Shape::scalar, f.body.ellipsoid.a, "m", "Reference radius of J2"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Gravitational acceleration, integration frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_round(f, where, "J2 gravity");
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<J2GravityBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Atmosphere

std::vector<OutputSpec> atmosphere_outputs() {
    return {{"density", Shape::scalar, "kg/m^3", "Air density"},
            {"pressure", Shape::scalar, "Pa", "Static pressure"},
            {"temperature", Shape::scalar, "K", "Temperature"},
            {"speed_of_sound", Shape::scalar, "m/s", "Speed of sound"}};
}

class Us1976Block final : public Block {
public:
    explicit Us1976Block(const ModelContext& c)
        : Block("model '" + c.name() + "'"), h_(c.var("geo.altitude").offset),
          dt_(c.param("temperature_offset").offset), p0_(c.param("sea_level_pressure").offset),
          out_(c.output("density").offset) {
        add_read(c.var("geo.altitude"));
        add_read(c.param("temperature_offset"));
        add_read(c.param("sea_level_pressure"));
        for (const auto& o : atmosphere_outputs()) {
            add_write(c.output(o.name));
        }
        // The four outputs are registered one after the other.
        p_ = c.output("pressure").offset;
        t_ = c.output("temperature").offset;
        a_ = c.output("speed_of_sound").offset;
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const AtmosphereState s = us1976(v[h_], v[dt_], v[p0_]);
        v[out_] = s.density;
        v[p_] = s.pressure;
        v[t_] = s.temperature;
        v[a_] = s.speed_of_sound;
    }

private:
    int h_, dt_, p0_, out_, p_ = 0, t_ = 0, a_ = 0;
};

class Us1976 final : public ModelType {
public:
    std::string type() const override { return "us1976"; }
    ModelRole role() const override { return ModelRole::atmosphere; }
    std::string description() const override {
        return "US Standard Atmosphere 1976 up to 1000 km, continued above; or a day off the "
               "standard, warmer or colder at every pressure level and with another sea-level "
               "pressure.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"temperature_offset", Shape::scalar, 0.0, "K",
                 "Temperature above the standard's at every pressure level (ISA + offset), in "
                 "full up to 71 km of pressure altitude and fading out by 86 km"},
                {"sea_level_pressure", Shape::scalar, us1976_sea_level_pressure, "Pa",
                 "Pressure at altitude zero (QNH)"}};
    }
    std::vector<OutputSpec> outputs() const override { return atmosphere_outputs(); }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (!f.flat() && !f.body.earth()) {
            throw ConfigError(where, "the US Standard Atmosphere 1976 describes the Earth's air, "
                                     "and the central body is " +
                                         f.body.name + "; use \"exponential\" or \"custom\"");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<Us1976Block>(c);
    }
};

class ExponentialBlock final : public Block {
public:
    explicit ExponentialBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), h_(c.var("geo.altitude").offset),
          rho0_(c.param("surface_density").offset), scale_(c.param("scale_height").offset),
          temp_(c.param("air_temperature").offset), rho_(c.output("density").offset),
          p_(c.output("pressure").offset), t_(c.output("temperature").offset),
          a_(c.output("speed_of_sound").offset) {
        add_read(c.var("geo.altitude"));
        add_read(c.param("surface_density"));
        add_read(c.param("scale_height"));
        add_read(c.param("air_temperature"));
        for (const auto& o : atmosphere_outputs()) {
            add_write(c.output(o.name));
        }
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double rho = v[rho0_] * std::exp(-v[h_] / v[scale_]);
        v[rho_] = rho;
        v[t_] = v[temp_];
        v[p_] = rho * us1976_gas_constant * v[temp_];
        v[a_] = std::sqrt(us1976_gamma * us1976_gas_constant * v[temp_]);
    }

private:
    int h_, rho0_, scale_, temp_, rho_, p_, t_, a_;
};

class Exponential final : public ModelType {
public:
    std::string type() const override { return "exponential"; }
    ModelRole role() const override { return ModelRole::atmosphere; }
    std::string description() const override {
        return "Density falling exponentially with altitude, at a constant temperature.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"surface_density", Shape::scalar, nullptr, "kg/m^3", "Density at altitude zero"},
                {"scale_height", Shape::scalar, nullptr, "m",
                 "Altitude over which density falls by a factor e"},
                {"air_temperature", Shape::scalar, 288.15, "K",
                 "Temperature, for pressure and speed of sound"}};
    }
    std::vector<OutputSpec> outputs() const override { return atmosphere_outputs(); }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<ExponentialBlock>(c);
    }
};

class CustomAtmosphereBlock final : public Block {
public:
    explicit CustomAtmosphereBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), t_(c.param("temperature").offset),
          gamma_(c.param("gamma").offset), r_(c.param("gas_constant").offset),
          a_(c.output("speed_of_sound").offset) {
        add_read(c.param("temperature"));
        add_read(c.param("gamma"));
        add_read(c.param("gas_constant"));
        add_write(c.output("speed_of_sound"));
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        v[a_] = std::sqrt(v[gamma_] * v[r_] * v[t_]);
    }

private:
    int t_, gamma_, r_, a_;
};

class CustomAtmosphere final : public ModelType {
public:
    std::string type() const override { return "custom"; }
    ModelRole role() const override { return ModelRole::atmosphere; }
    std::string description() const override {
        return "Density, pressure and temperature given by the user, for example as tables of "
               "geo.altitude. The speed of sound follows from the temperature.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"density", Shape::scalar, nullptr, "kg/m^3", "Air density"},
                {"pressure", Shape::scalar, nullptr, "Pa", "Static pressure"},
                {"temperature", Shape::scalar, nullptr, "K", "Temperature"},
                {"gamma", Shape::scalar, us1976_gamma, "", "Ratio of specific heats"},
                {"gas_constant", Shape::scalar, us1976_gas_constant, "J/kg K",
                 "Specific gas constant"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"speed_of_sound", Shape::scalar, "m/s", "Speed of sound"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<CustomAtmosphereBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Thrust

class ThrustBlock final : public Block {
public:
    explicit ThrustBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), force_(c.param("reference_force").offset),
          exit_area_(c.param("exit_area").offset), p_ref_(c.param("reference_pressure").offset),
          out_force_(c.output("force").offset), out_magnitude_(c.output("magnitude").offset),
          out_moment_(c.output("moment").offset) {
        add_read(c.param("reference_force"));
        add_read(c.param("exit_area"));
        add_read(c.param("reference_pressure"));
        if (c.is_set("direction")) {
            // A direction in the body frame, for example from thrust vector control.
            direction_ = c.param("direction").offset;
            add_read(c.param("direction"));
            c_int_body_ = c.var("body.c_int_body").offset;
            add_read(c.var("body.c_int_body"));
        } else {
            x_axis_ = c.var("body.x_axis").offset;
            add_read(c.var("body.x_axis"));
        }
        if (c.is_set("position")) {
            position_ = c.param("position").offset;
            add_read(c.param("position"));
            cg_ = c.var("vehicle.center_of_mass").offset;
            add_read(c.var("vehicle.center_of_mass"));
        }
        add_write(c.output("moment"));
        if (c.has_var("atmosphere.pressure")) {
            p_amb_ = c.var("atmosphere.pressure").offset;
            add_read(c.var("atmosphere.pressure"));
        }
        add_write(c.output("force"));
        add_write(c.output("magnitude"));
        const bool flow = c.is_set("propellant_flow");
        const bool isp = c.is_set("specific_impulse");
        if (flow && isp) {
            throw ConfigError(c.where(),
                              "give either \"propellant_flow\" or \"specific_impulse\", not both");
        }
        if (flow || isp) {
            source_ = flow ? c.param("propellant_flow").offset : c.param("specific_impulse").offset;
            use_isp_ = isp;
            add_read(flow ? c.param("propellant_flow") : c.param("specific_impulse"));
            out_flow_ = c.output("mass_flow").offset;
            add_write(c.output("mass_flow"));
        }
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double p_amb = p_amb_ >= 0 ? v[p_amb_] : 0.0;
        const double magnitude = v[force_] + (v[p_ref_] - p_amb) * v[exit_area_];
        v[out_magnitude_] = magnitude;
        Vec3 f_body{magnitude, 0.0, 0.0};
        if (direction_ >= 0) {
            f_body = magnitude * normalized(Vec3::load(v.subspan(direction_)), Vec3{1.0, 0.0, 0.0});
            (Mat3::load(v.subspan(c_int_body_)) * f_body).store(v.subspan(out_force_));
        } else {
            // Along the body x axis.
            const std::span<const double> x = v.subspan(x_axis_, 3);
            v[out_force_ + 0] = magnitude * x[0];
            v[out_force_ + 1] = magnitude * x[1];
            v[out_force_ + 2] = magnitude * x[2];
        }
        if (position_ >= 0) {
            cross(Vec3::load(v.subspan(position_)) - Vec3::load(v.subspan(cg_)), f_body).store(v.subspan(out_moment_));
        } else {
            Vec3{}.store(v.subspan(out_moment_));
        }
        if (out_flow_ >= 0) {
            v[out_flow_] = use_isp_ ? v[force_] / (v[source_] * standard_gravity) : v[source_];
        }
    }

private:
    int force_, exit_area_, p_ref_, out_force_, out_magnitude_, out_moment_;
    int x_axis_ = -1, direction_ = -1, c_int_body_ = -1, position_ = -1, cg_ = -1;
    int p_amb_ = -1, source_ = -1, out_flow_ = -1;
    bool use_isp_ = false;
};

class Thrust final : public ModelType {
public:
    std::string type() const override { return "thrust"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "Thrust along the body x axis, or along a given direction, with a correction for "
               "ambient pressure: reference_force + (reference_pressure - ambient pressure) * "
               "exit_area.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"reference_force", Shape::scalar, nullptr, "N", "Thrust at the reference pressure"},
            {"exit_area", Shape::scalar, 0.0, "m^2",
             "Nozzle exit area, for the pressure correction and the jet damping across the exit"},
            {"reference_pressure", Shape::scalar, 0.0, "Pa",
             "Ambient pressure at which force is given; 0 means force is the vacuum thrust"},
            {"propellant_flow", Shape::scalar, nullptr, "kg/s",
             "Propellant mass flow, given directly instead of specific_impulse"},
            {"specific_impulse", Shape::scalar, nullptr, "s",
             "Specific impulse at the reference pressure; mass flow = reference_force / (Isp g0)"},
            {"direction", Shape::vec3, nullptr, "",
             "Thrust direction in the body frame (any length); the body x axis if not set"},
            {"position", Shape::vec3, nullptr, "m",
             "Centre of the nozzle's exit, where the thrust acts, body frame, from the vehicle's "
             "reference point. With it, a six-degree-of-freedom flight adds the terms of the "
             "changing mass (jet damping and others). If not set: the centre of mass, no moment "
             "and no such terms"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {
            {"force", Shape::vec3, "N", "Thrust force, integration frame"},
            {"magnitude", Shape::scalar, "N", "Thrust after the pressure correction"},
            {"mass_flow", Shape::scalar, "kg/s", "Propellant mass flow"},
            {"moment", Shape::vec3, "N m", "Thrust moment about the centre of mass, body frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<ThrustBlock>(c);
    }
    std::optional<NozzleSpec> nozzle() const override {
        return NozzleSpec{"mass_flow", "position", "direction", "exit_area"};
    }
};

// ---------------------------------------------------------------------------------------------
// Drag

class DragBlock final : public Block {
public:
    explicit DragBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), cd_(c.param("cd").offset),
          area_(c.param("reference_area").offset), q_(c.var("aero.dynamic_pressure").offset),
          vel_(c.var("aero.velocity").offset), speed_(c.var("aero.airspeed").offset),
          out_(c.output("force").offset) {
        add_read(c.param("cd"));
        add_read(c.param("reference_area"));
        add_read(c.var("aero.dynamic_pressure"));
        add_read(c.var("aero.velocity"));
        add_read(c.var("aero.airspeed"));
        add_write(c.output("force"));
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double speed = v[speed_];
        const double k = speed > 0.0 ? -v[q_] * v[area_] * v[cd_] / speed : 0.0;
        v[out_ + 0] = k * v[vel_ + 0];
        v[out_ + 1] = k * v[vel_ + 1];
        v[out_ + 2] = k * v[vel_ + 2];
    }

private:
    int cd_, area_, q_, vel_, speed_, out_;
};

class DragOnly final : public ModelType {
public:
    std::string type() const override { return "drag_only"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "Drag opposite the air-relative velocity: dynamic pressure * reference area * cd.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"cd", Shape::scalar, nullptr, "", "Drag coefficient"},
            {"reference_area", Shape::scalar, "vehicle.reference_area", "m^2", "Reference area"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Drag force, integration frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<DragBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Generic force

class GenericForceBlock final : public Block {
public:
    explicit GenericForceBlock(const ModelContext& c)
        : Block("model '" + c.name() + "'"), comp_(c.param("components").offset),
          out_(c.output("force").offset) {
        add_read(c.param("components"));
        add_write(c.output("force"));
        const std::string frame = c.options().at("frame").get<std::string>();
        if (frame == "ned") {
            matrix_ = c.var("frame.c_int_ned").offset;
            add_read(c.var("frame.c_int_ned"));
        } else if (frame == "body") {
            matrix_ = c.var("body.c_int_body").offset;
            add_read(c.var("body.c_int_body"));
        }
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 f = Vec3::load(v.subspan(comp_));
        if (matrix_ >= 0) {
            f = Mat3::load(v.subspan(matrix_)) * f;
        }
        f.store(v.subspan(out_));
    }

private:
    int comp_, out_;
    int matrix_ = -1;
};

class GenericForce final : public ModelType {
public:
    std::string type() const override { return "force"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "A force given entirely by its components, in a chosen frame.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"components", Shape::vec3, json::array({0.0, 0.0, 0.0}), "N",
                 "Force components in the chosen frame"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"frame",
                 nullptr,
                 true,
                 {"integration", "ned", "body"},
                 "Frame of the components: the integration frame, local north-east-down at the "
                 "vehicle, or the body frame"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Force, integration frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<GenericForceBlock>(c);
    }
};

} // namespace

void register_builtin_models(ModelRegistry& r) {
    r.add(std::make_shared<ConstantGravity>());
    r.add(std::make_shared<PointMassGravity>());
    r.add(std::make_shared<J2Gravity>());
    r.add(std::make_shared<Us1976>());
    r.add(std::make_shared<Exponential>());
    r.add(std::make_shared<CustomAtmosphere>());
    r.add(std::make_shared<Thrust>());
    r.add(std::make_shared<DragOnly>());
    r.add(std::make_shared<GenericForce>());
}

} // namespace flukt
