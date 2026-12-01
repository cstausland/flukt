// General aerodynamics: force and moment coefficients in any axes, for aircraft and other bodies
// that are not axisymmetric.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

#include <cmath>

namespace flukt {

namespace {

enum class ForceAxes { body, stability, wind };

/// Force and moment from coefficients. The force coefficients are along the body axes (x, y, z),
/// or drag, side force and lift in the stability or wind axes; the moment coefficients are about
/// the body axes or the stability axes, at the reference point.
class CoefficientsBlock final : public Block {
public:
    CoefficientsBlock(const ModelContext& c, ForceAxes force_axes, bool stability_moments)
        : Block("model '" + c.name() + "'"), force_axes_(force_axes),
          stability_moments_(stability_moments) {
        auto param = [&](const char* p) {
            const VarRef r = c.param(p);
            add_read(r);
            return r.offset;
        };
        auto var = [&](const char* n) {
            const VarRef r = c.var(n);
            add_read(r);
            return r.offset;
        };
        auto output = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        cf_ = param("force_coefficients");
        cm_ = param("moment_coefficients");
        area_ = param("reference_area");
        span_ = param("reference_span");
        chord_ = param("reference_chord");
        point_ = param("reference_point");
        cg_ = var("vehicle.center_of_mass");
        q_ = var("aero.dynamic_pressure");
        v_body_ = var("aero.velocity_body");
        c_int_body_ = var("body.c_int_body");
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double qs = v[q_] * v[area_];
        const Vec3 cf = Vec3::load(v.subspan(cf_));
        const Vec3 cm = Vec3::load(v.subspan(cm_));
        const Vec3 vb = Vec3::load(v.subspan(v_body_));
        // The angle of attack and sideslip, without trigonometric functions.
        const double uw = std::hypot(vb.x, vb.z);
        const double speed = std::hypot(uw, vb.y);
        const double cos_a = uw > 0.0 ? vb.x / uw : 1.0;
        const double sin_a = uw > 0.0 ? vb.z / uw : 0.0;
        Vec3 f;
        switch (force_axes_) {
        case ForceAxes::body:
            f = cf * qs;
            break;
        case ForceAxes::stability: {
            // Drag against x_s = (cos a, 0, sin a), side force along y, lift against
            // z_s = (-sin a, 0, cos a).
            const double d = cf.x, s = cf.y, l = cf.z;
            f = Vec3{-d * cos_a + l * sin_a, s, -d * sin_a - l * cos_a} * qs;
            break;
        }
        case ForceAxes::wind: {
            // x_w along the airflow, z_w = z_s, y_w = z_w x x_w.
            const double cos_b = speed > 0.0 ? uw / speed : 1.0;
            const double sin_b = speed > 0.0 ? vb.y / speed : 0.0;
            const Vec3 xw{cos_a * cos_b, sin_b, sin_a * cos_b};
            const Vec3 yw{-cos_a * sin_b, cos_b, -sin_a * sin_b};
            const Vec3 zw{-sin_a, 0.0, cos_a};
            f = (xw * -cf.x + yw * cf.y - zw * cf.z) * qs;
            break;
        }
        }
        // Rolling and yawing moments on the span, the pitching moment on the chord.
        Vec3 m{qs * v[span_] * cm.x, qs * v[chord_] * cm.y, qs * v[span_] * cm.z};
        if (stability_moments_) {
            m = Vec3{m.x * cos_a - m.z * sin_a, m.y, m.x * sin_a + m.z * cos_a};
        }
        // The coefficients are about the reference point; the moment is about the centre of mass.
        m += cross(Vec3::load(v.subspan(point_)) - Vec3::load(v.subspan(cg_)), f);
        f.store(v.subspan(force_body_));
        (Mat3::load(v.subspan(c_int_body_)) * f).store(v.subspan(force_));
        m.store(v.subspan(moment_));
    }

private:
    ForceAxes force_axes_;
    bool stability_moments_;
    int cf_, cm_, area_, span_, chord_, point_, cg_, q_, v_body_, c_int_body_;
    int force_, force_body_, moment_;
};

class Coefficients final : public ModelType {
public:
    std::string type() const override { return "coefficients"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "Aerodynamic force and moment from coefficients, for any shape: force "
               "coefficients along the body axes or as drag, side force and lift, and rolling, "
               "pitching and yawing moment coefficients about a reference point.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"force_coefficients", Shape::vec3, json::array({0.0, 0.0, 0.0}), "",
             "With \"force_axes\": \"body\", along the body x, y and z axes; with \"stability\" "
             "or \"wind\", drag (positive backwards), side force (positive to the right) and "
             "lift (positive up)"},
            {"moment_coefficients", Shape::vec3, json::array({0.0, 0.0, 0.0}), "",
             "Rolling (on the span), pitching (on the chord) and yawing (on the span) moment "
             "coefficients about the reference point, positive right wing down, nose up and "
             "nose right"},
            {"reference_area", Shape::scalar, "vehicle.reference_area", "m^2", "Reference area"},
            {"reference_span", Shape::scalar, "vehicle.reference_length", "m",
             "Reference length of the rolling and yawing moments, usually the wing span"},
            {"reference_chord", Shape::scalar, "vehicle.reference_length", "m",
             "Reference length of the pitching moment, usually the mean aerodynamic chord"},
            {"reference_point", Shape::vec3, json::array({0.0, 0.0, 0.0}), "m",
             "Moment reference point, body frame, from the vehicle's reference point"},
        };
    }
    std::vector<OptionSpec> options() const override {
        return {{"force_axes",
                 "body",
                 false,
                 {"body", "stability", "wind"},
                 "Axes of the force coefficients"},
                {"moment_axes",
                 "body",
                 false,
                 {"body", "stability"},
                 "Axes of the moment coefficients"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Aerodynamic force, integration frame"},
                {"force_body", Shape::vec3, "N", "Aerodynamic force, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Aerodynamic moment about the centre of mass, body frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const std::string axes = c.options().at("force_axes").get<std::string>();
        const ForceAxes fa = axes == "stability" ? ForceAxes::stability
                             : axes == "wind"    ? ForceAxes::wind
                                                 : ForceAxes::body;
        const bool stability = c.options().at("moment_axes").get<std::string>() == "stability";
        return std::make_unique<CoefficientsBlock>(c, fa, stability);
    }
};

} // namespace

void register_aircraft_models(ModelRegistry& registry) {
    registry.add(std::make_shared<Coefficients>());
}

} // namespace flukt
