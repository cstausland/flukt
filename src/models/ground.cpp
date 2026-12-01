// Contact with the ground: landing gear, skids and other points that touch the terrain.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/models/terrain.hpp>

#include <algorithm>
#include <cmath>

namespace flukt {

namespace {

/// Bristle damping: the time constant that damps the friction's spring by half of critical
/// when it carries the weight on it, sqrt(L / g), at slip speeds well below sqrt(g L), the
/// speeds of the spring's own oscillation. Faster slips are not damped (the micro-damping of
/// the LuGre model that fades with speed), so that friction stays mu N while sliding and the
/// damping gives no impulse of its own as the bristles load up.
double bristle_damping(double length, double slip) {
    const double fade = slip * slip / (9.80665 * length);
    return std::sqrt(length / 9.80665) * std::exp(-fade);
}

/// How fast the deflection of the friction's bristles relaxes while the point is off the
/// ground.
constexpr double free_relaxation = 0.05; // s

/// The shortest time in which the bristles saturate while the point slides. Dahl's model
/// saturates them at the rate |v| / (mu L), which for a rolling wheel (mu = 0.02, L = 1 cm)
/// at 30 m/s is 150,000 per second, far too stiff to integrate; beyond the speed mu L / this
/// time the deflection runs on past its limit, and the force is held at mu N.
constexpr double saturation_time = 0.01; // s

/// The rate of a bristle's deflection z along a direction of slip speed v, with the limit
/// mu L of its deflection and the speed `slip` that saturates it (|v|, or the whole slip for
/// a skid), plus `relax` z (a tyre's relaxation as it rolls).
double bristle_rate(double z, double v, double slip, double limit, double relax) {
    if (!(limit > 0.0)) {
        return -z / saturation_time; // no friction this way: the deflection goes
    }
    return v - (std::min(slip, limit / saturation_time) / limit + relax) * z;
}

/// One point that touches the ground: a wheel on its strut, or a skid.
///
/// The strut is a spring and a damper along the terrain's normal: N = k d + c d' while the point
/// is d below the ground, never pulling. Friction acts in the ground's plane through bristles,
/// deflections that the ground holds while the point sticks and that saturate when it slides
/// (Dahl's model): a deflection z with stiffness N / L, where L is the presliding length, and
///   dz/dt = v - min(|v|, mu L / t_s) z / (mu L),   force -(N / L) clamp(z, -mu L, mu L),
/// so that sliding gives mu N against the slip, and a load below mu N holds the point still.
/// (Dahl's own rate |v| is capped so that the bristles saturate in no less than t_s.)
/// For a wheel the bristles act along its heading with the rolling friction, or the brakes'
/// (rolling + brake (friction - rolling)), and across it as a tyre with cornering stiffness
/// C N per radian and relaxation length l: across, L = l / C and
///   dz/dt = v_side - (|v_roll| / l + |v_side| / (mu L)) z.
class LandingGearBlock final : public Block {
public:
    LandingGearBlock(const ModelContext& c, bool wheel)
        : Block("model '" + c.name() + "'"), wheel_(wheel), frames_(&c.frames()),
          rotating_(!c.frames().flat() && c.frames().frame == IntegrationFrame::inertial) {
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
        position_ = param("position");
        stiffness_ = param("stiffness");
        damping_ = param("damping");
        if (c.is_set("damping_rebound")) {
            rebound_ = param("damping_rebound");
        }
        friction_ = param("friction");
        presliding_ = param("presliding");
        if (wheel_) {
            rolling_ = param("rolling_friction");
            brake_ = param("brake");
            steering_ = param("steering");
            cornering_ = param("cornering");
            relaxation_ = param("relaxation_length");
        }
        z_x_ = var((c.name() + ".deflection_x").c_str());
        z_y_ = var((c.name() + ".deflection_y").c_str());
        cg_ = var("vehicle.center_of_mass");
        r_ = var("state.position");
        v_ = var("geo.velocity_relative");
        w_ = var("body.angular_velocity_earth");
        c_int_body_ = var("body.c_int_body");
        if (rotating_) {
            c_int_fixed_ = var("frame.c_int_fixed");
        }
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
        compression_ = output("compression");
        compression_rate_ = output("compression_rate");
        normal_ = output("normal_force");
        roll_speed_ = output("rolling_speed");
        side_speed_ = output("side_speed");
        z_x_rate_ = output("deflection_x_rate");
        z_y_rate_ = output("deflection_y_rate");
        contact_ = output("contact");
        // Touching down and lifting off: the integrator stops exactly there.
        add_kink(c.output("contact"));
        set_cache_size(c.frames().terrain ? c.frames().terrain->cache_size() : 0);
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c = Mat3::load(v.subspan(c_int_body_));
        const Vec3 arm = Vec3::load(v.subspan(position_)) - Vec3::load(v.subspan(cg_));
        // The point and its velocity relative to the ground, integration frame.
        const Vec3 point = Vec3::load(v.subspan(r_)) + c * arm;
        const Vec3 velocity =
            Vec3::load(v.subspan(v_)) + c * cross(Vec3::load(v.subspan(w_)), arm);
        const Mat3 c_int_fixed = rotating_ ? Mat3::load(v.subspan(c_int_fixed_)) : Mat3::identity();
        const TerrainPoint ground =
            terrain_under(*frames_, transpose_times(c_int_fixed, point), cache(ctx));
        if (ground.outside && ctx.diagnostics != nullptr) {
            ctx.diagnostics->report_outside(this);
        }
        const Vec3 n = c_int_fixed * ground.normal;
        // Depth below the ground along its normal, and its rate (the ground locally flat).
        const double depth = -ground.height_above * dot(ground.normal, ground.up);
        const double depth_rate = -dot(velocity, n);
        const double damping = depth_rate < 0.0 && rebound_ >= 0 ? v[rebound_] : v[damping_];
        const double strut = v[stiffness_] * depth + damping * depth_rate;
        const double normal = depth > 0.0 ? std::max(0.0, strut) : 0.0;
        // The axes of the contact in the ground's plane: x along the wheel's heading (or the
        // body's x axis), y to its right, with the normal up.
        const double steer = wheel_ ? v[steering_] : 0.0;
        Vec3 heading = c * Vec3{std::cos(steer), std::sin(steer), 0.0};
        heading -= n * dot(heading, n);
        if (norm(heading) < 1e-9) {
            heading = c * Vec3{0.0, 0.0, 1.0}; // pointing along the normal: any direction
            heading -= n * dot(heading, n);
        }
        const Vec3 x = normalized(heading);
        const Vec3 y = cross(-n, x);
        const double vx = dot(velocity, x);
        const double vy = dot(velocity, y);
        // The bristles.
        const double zx = v[z_x_], zy = v[z_y_];
        const double mu = v[friction_];
        double length_x = v[presliding_], length_y = length_x;
        double mu_x = mu, mu_y = mu;
        double zx_rate = 0.0, zy_rate = 0.0;
        double slip_x = std::abs(vx), slip_y = std::abs(vy);
        if (wheel_) {
            const double brake = std::clamp(v[brake_], 0.0, 1.0);
            mu_x = v[rolling_] + brake * (mu - v[rolling_]);
            length_y = v[relaxation_] / v[cornering_];
        }
        const double limit_x = mu_x * length_x, limit_y = mu_y * length_y;
        if (normal > 0.0) {
            if (wheel_) {
                zx_rate = bristle_rate(zx, vx, slip_x, limit_x, 0.0);
                zy_rate = bristle_rate(zy, vy, slip_y, limit_y, std::abs(vx) / v[relaxation_]);
            } else {
                const double slip = std::hypot(vx, vy);
                zx_rate = bristle_rate(zx, vx, slip, limit_x, 0.0);
                zy_rate = bristle_rate(zy, vy, slip, limit_y, 0.0);
                slip_x = slip;
                slip_y = slip;
            }
        } else {
            zx_rate = -zx / free_relaxation;
            zy_rate = -zy / free_relaxation;
        }
        // The force of the deflection, at most mu N, and of the bristles' damping.
        auto held = [](double z, double limit) { return std::clamp(z, -limit, limit); };
        const double fx = -normal / length_x *
                          (held(zx, limit_x) + bristle_damping(length_x, slip_x) * zx_rate);
        const double fy = -normal / length_y *
                          (held(zy, limit_y) + bristle_damping(length_y, slip_y) * zy_rate);
        const Vec3 f = n * normal + x * fx + y * fy;
        const Vec3 fb = transpose_times(c, f);
        f.store(v.subspan(force_));
        fb.store(v.subspan(force_body_));
        cross(arm, fb).store(v.subspan(moment_));
        v[compression_] = depth;
        v[contact_] = std::min(depth, strut / v[stiffness_]);
        v[compression_rate_] = depth_rate;
        v[normal_] = normal;
        v[roll_speed_] = vx;
        v[side_speed_] = vy;
        v[z_x_rate_] = zx_rate;
        v[z_y_rate_] = zy_rate;
    }

    std::string explain_outside(std::span<const double>, const VariableTable&) const override {
        return label() + " touches the terrain (run.terrain) outside its table";
    }

private:
    bool wheel_;
    const FrameSetup* frames_;
    bool rotating_;
    int position_, stiffness_, damping_, rebound_ = -1, friction_, presliding_;
    int rolling_ = -1, brake_ = -1, steering_ = -1, cornering_ = -1, relaxation_ = -1;
    int z_x_, z_y_, cg_, r_, v_, w_, c_int_body_, c_int_fixed_ = -1;
    int force_, force_body_, moment_, compression_, compression_rate_, normal_, contact_ = -1;
    int roll_speed_, side_speed_, z_x_rate_, z_y_rate_;
};

class LandingGear final : public ModelType {
public:
    std::string type() const override { return "landing_gear"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "A point that touches the ground (run.terrain): a wheel on a sprung and damped "
               "strut, with rolling friction, brakes, steering and a tyre's cornering, or a skid "
               "that slides with friction. Friction holds the point still below its limit.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"position", Shape::vec3, nullptr, "m",
             "The point that touches the ground with the strut fully extended (the bottom of "
             "the tyre), body frame, from the vehicle's reference point"},
            {"stiffness", Shape::scalar, nullptr, "N/m", "Stiffness of the strut (or the skid)"},
            {"damping", Shape::scalar, 0.0, "N s/m", "Damping of the strut while it compresses"},
            {"damping_rebound", Shape::scalar, nullptr, "N s/m",
             "Damping while the strut extends; the same as \"damping\" when not set"},
            {"friction", Shape::scalar, 0.8, "",
             "Friction coefficient of sliding: a skid's in every direction, a tyre's across its "
             "heading and with the brakes full on (0.8 on dry concrete, 0.3 to 0.5 wet, 0.1 on "
             "ice)"},
            {"presliding", Shape::scalar, 0.01, "m",
             "How far the contact gives before friction is fully developed: the bristles' "
             "length (along a wheel's heading, and in every direction for a skid)"},
            {"rolling_friction", Shape::scalar, 0.02, "", "A wheel's rolling friction coefficient"},
            {"brake", Shape::scalar, 0.0, "",
             "A wheel's brake, from 0 (off) to 1 (full: the friction coefficient)"},
            {"steering", Shape::scalar, 0.0, "rad",
             "A wheel's heading from the body x axis, about the body z axis (positive to the "
             "right)"},
            {"cornering", Shape::scalar, 8.0, "1/rad",
             "A tyre's cornering stiffness per newton of load: side force per radian of slip "
             "angle, divided by the load"},
            {"relaxation_length", Shape::scalar, 0.5, "m",
             "How far a tyre rolls before its side force builds up (about its radius)"},
        };
    }
    std::vector<OptionSpec> options() const override {
        return {{"kind",
                 "wheel",
                 false,
                 {"wheel", "skid"},
                 "A wheel that rolls along its heading, or a skid that slides in every "
                 "direction"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Force of the ground, integration frame"},
                {"force_body", Shape::vec3, "N", "Force of the ground, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Moment of the ground's force about the centre of mass, body frame"},
                {"compression", Shape::scalar, "m",
                 "How far the point is below the ground, along its normal (negative: above it)"},
                {"compression_rate", Shape::scalar, "m/s", "Rate of the compression"},
                {"contact", Shape::scalar, "m",
                 "Positive while the ground pushes on the point: the smaller of the compression "
                 "and the strut's force over its stiffness. Contact begins and ends where it "
                 "crosses zero, and the integrator stops exactly there"},
                {"normal_force", Shape::scalar, "N", "The ground's force along its normal"},
                {"rolling_speed", Shape::scalar, "m/s",
                 "The point's speed over the ground along the wheel's heading (the body x axis "
                 "for a skid)"},
                {"side_speed", Shape::scalar, "m/s", "The point's speed over the ground across it"},
                {"deflection_x_rate", Shape::scalar, "m/s", "Rate of deflection_x"},
                {"deflection_y_rate", Shape::scalar, "m/s", "Rate of deflection_y"}};
    }
    std::vector<StateSpec> states(const json&, const std::string&) const override {
        return {{"deflection_x", "deflection_x_rate", 0.0, "m",
                 "Deflection of the friction's bristles along the heading"},
                {"deflection_y", "deflection_y_rate", 0.0, "m",
                 "Deflection of the friction's bristles across the heading"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<LandingGearBlock>(c, c.options().at("kind") == "wheel");
    }
};

} // namespace

void register_ground_models(ModelRegistry& registry) {
    registry.add(std::make_shared<LandingGear>());
}

} // namespace flukt
