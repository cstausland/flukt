// Built-in model types for six degrees of freedom and for wind.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

#include <cmath>

namespace flukt {

namespace {

/// Declares reads and writes by name, like the built-in simulation blocks.
class ModelBlock : public Block {
protected:
    explicit ModelBlock(const ModelContext& c) : Block("model '" + c.name() + "'"), c_(&c) {}
    int param(std::string_view p) {
        const VarRef r = c_->param(p);
        add_read(r);
        return r.offset;
    }
    int var(std::string_view name) {
        const VarRef r = c_->var(name);
        add_read(r);
        return r.offset;
    }
    int output(std::string_view o) {
        const VarRef r = c_->output(o);
        add_write(r);
        return r.offset;
    }
    /// Only valid in the constructor.
    const ModelContext& ctx() const { return *c_; }

private:
    const ModelContext* c_;
};

// ---------------------------------------------------------------------------------------------
// Axisymmetric aerodynamics

class AxisymmetricBlock final : public ModelBlock {
public:
    explicit AxisymmetricBlock(const ModelContext& c) : ModelBlock(c) {
        ca_ = param("ca");
        cn_ = param("cn");
        cm_ = param("cm");
        cmq_ = param("cmq");
        clp_ = param("clp");
        cl_ = param("cl");
        cyp_ = param("cyp");
        cnp_ = param("cnp");
        area_ = param("reference_area");
        length_ = param("reference_length");
        point_ = param("reference_point");
        cg_ = var("vehicle.center_of_mass");
        q_ = var("aero.dynamic_pressure");
        speed_ = var("aero.airspeed");
        v_body_ = var("aero.velocity_body");
        rates_ = var("aero.angular_velocity");
        c_int_body_ = var("body.c_int_body");
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double qs = v[q_] * v[area_];
        const double l = v[length_];
        const Vec3 vb = Vec3::load(v.subspan(v_body_));
        // Axial force, and normal force against the crossflow.
        Vec3 f{-qs * v[ca_], 0.0, 0.0};
        Vec3 m{qs * l * v[cl_], 0.0, 0.0};
        const double crossflow = std::hypot(vb.y, vb.z);
        const double speed = v[speed_];
        const Vec3 w = Vec3::load(v.subspan(rates_));
        if (crossflow > 0.0) {
            const Vec3 e{0.0, vb.y / crossflow, vb.z / crossflow}; // crossflow direction
            f -= (qs * v[cn_]) * e;
            // Pitching moment in the plane of the total angle of attack: positive raises the
            // nose away from the crossflow (about e x body x).
            m += (qs * l * v[cm_]) * Vec3{0.0, e.z, -e.y};
            // Magnus force and moment of the spin p: the force along x x e, out of the plane
            // of the angle of attack; the moment turns the nose towards it (about -e).
            if (speed > 0.0) {
                const double spin = w.x * l / (2.0 * speed);
                const Vec3 side{0.0, -e.z, e.y}; // x x e
                f += (qs * v[cyp_] * spin) * side;
                m -= (qs * l * v[cnp_] * spin) * e;
            }
        }
        // Damping, with the rotation relative to the air.
        if (speed > 0.0) {
            const double k = qs * l * l / (2.0 * speed);
            m += k * Vec3{v[clp_] * w.x, v[cmq_] * w.y, v[cmq_] * w.z};
        }
        // Forces act at the reference point; moments are about the centre of mass.
        m += cross(Vec3::load(v.subspan(point_)) - Vec3::load(v.subspan(cg_)), f);
        f.store(v.subspan(force_body_));
        (Mat3::load(v.subspan(c_int_body_)) * f).store(v.subspan(force_));
        m.store(v.subspan(moment_));
    }

private:
    int ca_, cn_, cm_, cmq_, clp_, cl_, cyp_, cnp_, area_, length_, point_, cg_;
    int q_, speed_, v_body_, rates_, c_int_body_, force_, force_body_, moment_;
};

class Axisymmetric final : public ModelType {
public:
    std::string type() const override { return "axisymmetric"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "Aerodynamics of an axisymmetric body in the plane of the total angle of attack: "
               "axial force, normal force, pitching moment, pitch and roll damping, roll moment, "
               "and the Magnus force and moment of its spin.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"ca", Shape::scalar, nullptr, "", "Axial force coefficient (positive backwards)"},
            {"cn", Shape::scalar, nullptr, "",
             "Normal force coefficient, positive against the crossflow; usually a table of "
             "aero.mach and aero.alpha_total"},
            {"cm", Shape::scalar, 0.0, "",
             "Pitching moment coefficient about the reference point, in the plane of the total "
             "angle of attack; positive raises the nose further"},
            {"cmq", Shape::scalar, 0.0, "", "Pitch and yaw damping coefficient, per q L / (2 V)"},
            {"clp", Shape::scalar, 0.0, "", "Roll damping coefficient, per p L / (2 V)"},
            {"cl", Shape::scalar, 0.0, "", "Roll moment coefficient, for example from fin cant"},
            {"cyp", Shape::scalar, 0.0, "",
             "Magnus force coefficient, per p L / (2 V) with p the spin: along x x c, where c "
             "is the direction of the crossflow (usually proportional to the angle of attack: "
             "C_Npa sin(alpha_total))"},
            {"cnp", Shape::scalar, 0.0, "",
             "Magnus moment coefficient about the reference point, per p L / (2 V): about -c, "
             "the way a positive Magnus force ahead of the reference point would turn the "
             "body"},
            {"reference_area", Shape::scalar, "vehicle.reference_area", "m^2", "Reference area"},
            {"reference_length", Shape::scalar, "vehicle.reference_length", "m",
             "Reference length (usually the diameter)"},
            {"reference_point", Shape::vec3, json::array({0.0, 0.0, 0.0}), "m",
             "Point where the forces act and about which cm is given, body frame, from the "
             "vehicle's reference point. With cm = 0 this is the centre of pressure."},
        };
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Aerodynamic force, integration frame"},
                {"force_body", Shape::vec3, "N", "Aerodynamic force, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Aerodynamic moment about the centre of mass, body frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<AxisymmetricBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Generic moment

class GenericMomentBlock final : public ModelBlock {
public:
    explicit GenericMomentBlock(const ModelContext& c) : ModelBlock(c) {
        comp_ = param("components");
        const std::string frame = c.options().at("frame").get<std::string>();
        if (frame != "body") {
            c_int_body_ = var("body.c_int_body");
            if (frame == "ned") {
                c_int_ned_ = var("frame.c_int_ned");
            }
        }
        out_ = output("moment");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 m = Vec3::load(v.subspan(comp_));
        if (c_int_ned_ >= 0) {
            m = Mat3::load(v.subspan(c_int_ned_)) * m;
        }
        if (c_int_body_ >= 0) {
            m = transpose_times(Mat3::load(v.subspan(c_int_body_)), m);
        }
        m.store(v.subspan(out_));
    }

private:
    int comp_, out_;
    int c_int_body_ = -1, c_int_ned_ = -1;
};

class GenericMoment final : public ModelType {
public:
    std::string type() const override { return "moment"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "A moment about the centre of mass given entirely by its components, in a chosen "
               "frame.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"components", Shape::vec3, json::array({0.0, 0.0, 0.0}), "N m",
                 "Moment components in the chosen frame"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"frame",
                 nullptr,
                 true,
                 {"body", "ned", "integration"},
                 "Frame of the components: the body frame, local north-east-down at the vehicle, "
                 "or the integration frame"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"moment", Shape::vec3, "N m", "Moment about the centre of mass, body frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<GenericMomentBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Wind

std::vector<OutputSpec> wind_outputs() {
    return {{"velocity", Shape::vec3, "m/s",
             "Velocity of the air relative to the ground, integration frame"}};
}

class NedWindBlock final : public ModelBlock {
public:
    explicit NedWindBlock(const ModelContext& c) : ModelBlock(c) {
        comp_ = param("components");
        c_int_ned_ = var("frame.c_int_ned");
        out_ = output("velocity");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        (Mat3::load(v.subspan(c_int_ned_)) * Vec3::load(v.subspan(comp_))).store(v.subspan(out_));
    }

private:
    int comp_, c_int_ned_, out_;
};

class NedWind final : public ModelType {
public:
    std::string type() const override { return "ned"; }
    ModelRole role() const override { return ModelRole::wind; }
    std::string description() const override {
        return "Wind given as the north, east and down components of the air's velocity "
               "relative to the ground, for example as tables of geo.altitude.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"components", Shape::vec3, nullptr, "m/s",
                 "North, east and down velocity of the air relative to the ground"}};
    }
    std::vector<OutputSpec> outputs() const override { return wind_outputs(); }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<NedWindBlock>(c);
    }
};

class HorizontalWindBlock final : public ModelBlock {
public:
    explicit HorizontalWindBlock(const ModelContext& c) : ModelBlock(c) {
        speed_ = param("speed");
        from_ = param("from_direction");
        c_int_ned_ = var("frame.c_int_ned");
        out_ = output("velocity");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        // The air moves towards the opposite of the direction it comes from.
        const double s = v[speed_], from = v[from_];
        const Vec3 ned{-s * std::cos(from), -s * std::sin(from), 0.0};
        (Mat3::load(v.subspan(c_int_ned_)) * ned).store(v.subspan(out_));
    }

private:
    int speed_, from_, c_int_ned_, out_;
};

class HorizontalWind final : public ModelType {
public:
    std::string type() const override { return "horizontal"; }
    ModelRole role() const override { return ModelRole::wind; }
    std::string description() const override {
        return "Horizontal wind given by its speed and the direction it blows from, clockwise "
               "from north, as in weather reports.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"speed", Shape::scalar, nullptr, "m/s", "Wind speed"},
                {"from_direction", Shape::scalar, nullptr, "rad",
                 "Direction the wind blows from, clockwise from north"}};
    }
    std::vector<OutputSpec> outputs() const override { return wind_outputs(); }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<HorizontalWindBlock>(c);
    }
};

} // namespace

void register_6dof_models(ModelRegistry& r) {
    r.add(std::make_shared<Axisymmetric>());
    r.add(std::make_shared<GenericMoment>());
    r.add(std::make_shared<NedWind>());
    r.add(std::make_shared<HorizontalWind>());
}

} // namespace flukt
