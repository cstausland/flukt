// Models of the fluid the vehicle moves through and displaces: added mass and buoyancy.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

namespace flukt {

namespace {

/// Declares reads and writes by name.
class FluidBlock : public Block {
protected:
    explicit FluidBlock(const ModelContext& c) : Block("model '" + c.name() + "'"), c_(&c) {}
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
    const ModelContext& ctx() const { return *c_; }

private:
    const ModelContext* c_;
};

// ---------------------------------------------------------------------------------------------
// Added mass

/// The force and moment of the fluid that the body sets moving, by the equations of Kirchhoff
/// and Lamb. With u and w the velocity of the reference point and the rotation relative to the
/// fluid (body frame), the fluid's momentum and angular momentum are
///   P = A11 u + A12 w,   L = A12^T u + A22 w,
/// and it pushes on the body with
///   F = -(dP/dt + w x P),   M = -(dL/dt + w x L + u x P)   (about the reference point),
/// where d/dt is the rate of the body-frame components. The accelerations come from the loop
/// that solves the equations of motion together with the forces that depend on them.
class AddedMassBlock final : public FluidBlock {
public:
    explicit AddedMassBlock(const ModelContext& c) : FluidBlock(c) {
        a11_ = param("mass");
        if (c.is_set("inertia")) {
            a22_ = param("inertia");
        }
        if (c.is_set("coupling")) {
            a12_ = param("coupling");
        }
        if (c.is_set("reference_point")) {
            point_ = param("reference_point");
            cg_ = var("vehicle.center_of_mass");
        }
        vb_ = var("aero.velocity_body");
        vb_rate_ = var("aero.velocity_body_rate");
        w_ = var("aero.angular_velocity");
        // The angular acceleration matters only with an offset, rotational added mass or
        // coupling; without them the loop has only the linear acceleration to solve for.
        if (a22_ >= 0 || a12_ >= 0 || point_ >= 0) {
            w_rate_ = var("aero.angular_acceleration");
        }
        c_int_body_ = var("body.c_int_body");
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 w = Vec3::load(v.subspan(w_));
        const Vec3 w_rate = w_rate_ >= 0 ? Vec3::load(v.subspan(w_rate_)) : Vec3{};
        const Vec3 offset = point_ >= 0 ? Vec3::load(v.subspan(point_)) - Vec3::load(v.subspan(cg_))
                                        : Vec3{};
        // The reference point's velocity and its rate, from the centre of mass's.
        const Vec3 u = Vec3::load(v.subspan(vb_)) + cross(w, offset);
        const Vec3 u_rate = Vec3::load(v.subspan(vb_rate_)) + cross(w_rate, offset);
        const Mat3 a11 = Mat3::load(v.subspan(a11_));
        Vec3 p = a11 * u;
        Vec3 p_rate = a11 * u_rate;
        Vec3 l{};
        Vec3 l_rate{};
        if (a12_ >= 0) {
            const Mat3 a12 = Mat3::load(v.subspan(a12_));
            p += a12 * w;
            p_rate += a12 * w_rate;
            l += transpose_times(a12, u);
            l_rate += transpose_times(a12, u_rate);
        }
        if (a22_ >= 0) {
            const Mat3 a22 = Mat3::load(v.subspan(a22_));
            l += a22 * w;
            l_rate += a22 * w_rate;
        }
        const Vec3 f = -(p_rate + cross(w, p));
        const Vec3 m = -(l_rate + cross(w, l) + cross(u, p)) + cross(offset, f);
        f.store(v.subspan(force_body_));
        (Mat3::load(v.subspan(c_int_body_)) * f).store(v.subspan(force_));
        m.store(v.subspan(moment_));
    }

private:
    int a11_, a22_ = -1, a12_ = -1, point_ = -1, cg_ = -1;
    int vb_, vb_rate_, w_, w_rate_ = -1, c_int_body_, force_, force_body_, moment_;
};

class AddedMass final : public ModelType {
public:
    std::string type() const override { return "added_mass"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "The added mass of the fluid the body sets moving (Kirchhoff's equations): for "
               "airships, balloons and parachutes, whose added mass is a large part of their "
               "own.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"mass", Shape::mat3, nullptr, "kg",
             "Added mass for motion along the body axes: three numbers (a diagonal matrix) or "
             "all nine, row by row. For a sphere, half the mass of the fluid it displaces"},
            {"inertia", Shape::mat3, nullptr, "kg m^2",
             "Added moment of inertia for rotation about the body axes, about the reference "
             "point; zero when not set"},
            {"coupling", Shape::mat3, nullptr, "kg m",
             "Coupling of the fluid's momentum and the body's rotation (the upper right block of "
             "the 6 x 6 added mass matrix); zero when not set"},
            {"reference_point", Shape::vec3, nullptr, "m",
             "Point about which the added mass is given, usually the centre of the displaced "
             "volume, body frame, from the vehicle's reference point; the centre of mass when "
             "not set"},
        };
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Force of the added mass, integration frame"},
                {"force_body", Shape::vec3, "N", "Force of the added mass, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Moment of the added mass about the centre of mass, body frame"}};
    }
    void check(const FrameSetup&, const std::string&) const override {}
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<AddedMassBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Buoyancy

/// The pressure of the surrounding air or water on the displaced volume: the weight of the
/// fluid displaced, upwards. The fluid is at rest relative to the central body, so its pressure
/// balances gravity less the acceleration the body's rotation gives it:
///   F = -rho V (g - W x (W x r) - dW/dt x r),
/// the same vector whichever frame the motion is integrated in.
class BuoyancyBlock final : public FluidBlock {
public:
    explicit BuoyancyBlock(const ModelContext& c) : FluidBlock(c) {
        volume_ = param("volume");
        density_ = param("density");
        if (c.is_set("center_of_buoyancy")) {
            center_ = param("center_of_buoyancy");
            cg_ = var("vehicle.center_of_mass");
        }
        g_ = var("gravity.acceleration");
        if (!c.frames().flat()) {
            r_ = var("state.position");
            omega_ = var("frame.angular_velocity");
            if (!c.frames().constant_rotation()) {
                omega_rate_ = var("frame.angular_acceleration");
            }
        }
        c_int_body_ = var("body.c_int_body");
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
        displaced_ = output("displaced_mass");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 g = Vec3::load(v.subspan(g_));
        if (r_ >= 0) {
            const Vec3 r = Vec3::load(v.subspan(r_));
            const Vec3 w = Vec3::load(v.subspan(omega_));
            g -= cross(w, cross(w, r));
            if (omega_rate_ >= 0) {
                g -= cross(Vec3::load(v.subspan(omega_rate_)), r);
            }
        }
        const double displaced = v[density_] * v[volume_];
        const Vec3 f = g * -displaced;
        const Vec3 fb = transpose_times(Mat3::load(v.subspan(c_int_body_)), f);
        const Vec3 m = center_ >= 0
                           ? cross(Vec3::load(v.subspan(center_)) - Vec3::load(v.subspan(cg_)), fb)
                           : Vec3{};
        f.store(v.subspan(force_));
        fb.store(v.subspan(force_body_));
        m.store(v.subspan(moment_));
        v[displaced_] = displaced;
    }

private:
    int volume_, density_, center_ = -1, cg_ = -1, g_, r_ = -1, omega_ = -1, omega_rate_ = -1;
    int c_int_body_, force_, force_body_, moment_, displaced_;
};

class Buoyancy final : public ModelType {
public:
    std::string type() const override { return "buoyancy"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "The buoyancy of the air or water the vehicle displaces: the weight of the "
               "displaced fluid, upwards, at the centre of buoyancy.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"volume", Shape::scalar, nullptr, "m^3",
             "The volume displaced: the envelope of a balloon or an airship with its gas, or a "
             "body's own volume"},
            {"center_of_buoyancy", Shape::vec3, nullptr, "m",
             "The centre of buoyancy (the centroid of the displaced volume), body frame, from "
             "the vehicle's reference point; the centre of mass when not set, with no moment"},
            {"density", Shape::scalar, "atmosphere.density", "kg/m^3",
             "The density of the fluid displaced"},
        };
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Buoyancy, integration frame"},
                {"force_body", Shape::vec3, "N", "Buoyancy, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Moment of the buoyancy about the centre of mass, body frame"},
                {"displaced_mass", Shape::scalar, "kg", "The mass of the fluid displaced"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<BuoyancyBlock>(c);
    }
};

} // namespace

void register_fluid_models(ModelRegistry& registry) {
    registry.add(std::make_shared<AddedMass>());
    registry.add(std::make_shared<Buoyancy>());
}

} // namespace flukt
