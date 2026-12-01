// Parachutes: drag that grows as the canopy fills, in reefed stages, with the air it carries.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace flukt {

namespace {

/// One stage of the opening: from the drag area of the stage before, the canopy fills to
/// `area` in `fill` seconds, starting `start` seconds after deployment.
struct Stage {
    double start = 0.0;
    double area = 0.0; ///< NaN: the parameter drag_area (the last, full stage).
    double fill = 0.0; ///< NaN: the parameter fill_time.
};

/// A parachute's drag, opening in stages from its deployment (when the model becomes active):
/// within a stage the drag area grows from the stage before's to its own as
///   CdS = CdS_before + (CdS_stage - CdS_before) (t / t_fill)^n,
/// the filling curve of Knacke's method. The drag acts at the attachment point, against the
/// air's velocity there. With an added mass coefficient k, the canopy carries the air
/// m = k rho CdS^(3/2) with it, which pushes back on the vehicle as it accelerates and as the
/// canopy grows: F = -(m du/dt + dm/dt u + w x m u), u the attachment point's velocity relative
/// to the air (Kirchhoff's equations for an added mass the same in every direction).
class ParachuteBlock final : public Block {
public:
    ParachuteBlock(const ModelContext& c, std::vector<Stage> stages)
        : Block("model '" + c.name() + "'"), stages_(std::move(stages)) {
        auto param = [&](const char* p) {
            const VarRef r = c.param(p);
            add_read(r);
            return r.offset;
        };
        auto var = [&](const std::string& n) {
            const VarRef r = c.var(n);
            add_read(r);
            return r.offset;
        };
        auto output = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        area_ = param("drag_area");
        fill_ = param("fill_time");
        exponent_ = param("inflation_exponent");
        time_ = var(c.name() + ".time_open");
        rho_ = var("atmosphere.density");
        vb_ = var("aero.velocity_body");
        w_ = var("aero.angular_velocity");
        c_int_body_ = var("body.c_int_body");
        if (c.is_set("position")) {
            position_ = param("position");
            cg_ = var("vehicle.center_of_mass");
        }
        if (c.is_set("added_mass_coefficient")) {
            added_ = param("added_mass_coefficient");
            vb_rate_ = var("aero.velocity_body_rate");
            if (position_ >= 0) {
                w_rate_ = var("aero.angular_acceleration");
            }
        }
        force_ = output("force");
        force_body_ = output("force_body");
        moment_ = output("moment");
        drag_area_ = output("effective_drag_area");
        time_rate_ = output("time_open_rate");
        stage_change_ = output("stage_change");
        // Where a stage begins or has filled, the drag jumps or bends: the integrator stops
        // there. The fill times of the last stage come from a parameter, read when evaluated.
        add_kink(c.output("stage_change"));
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double t = v[time_];
        const double n = v[exponent_];
        // The drag area and its rate, from the stage the canopy is in.
        double before = 0.0, area = 0.0, area_rate = 0.0;
        double change = 1.0; // the product of (t - b) / (1 + |t - b|) over the times b
        double last = -1.0;
        auto boundary = [&](double b) {
            if (b > 0.0 && b != last) {
                change *= (t - b) / (1.0 + std::abs(t - b));
                last = b;
            }
        };
        for (const Stage& s : stages_) {
            const double fill_at = std::isnan(s.fill) ? v[fill_] : s.fill;
            boundary(s.start);
            boundary(s.start + fill_at);
        }
        for (const Stage& s : stages_) {
            if (t < s.start) {
                break;
            }
            const double target = std::isnan(s.area) ? v[area_] : s.area;
            const double fill = std::isnan(s.fill) ? v[fill_] : s.fill;
            const double x = fill > 0.0 ? (t - s.start) / fill : 1.0;
            if (x < 1.0) {
                area = before + (target - before) * std::pow(x, n);
                area_rate = (target - before) * n * std::pow(x, n - 1.0) / fill;
            } else {
                area = target;
                area_rate = 0.0;
            }
            before = target;
        }
        const Vec3 w = Vec3::load(v.subspan(w_));
        const Vec3 arm = position_ >= 0
                             ? Vec3::load(v.subspan(position_)) - Vec3::load(v.subspan(cg_))
                             : Vec3{};
        const Vec3 u = Vec3::load(v.subspan(vb_)) + cross(w, arm);
        const double rho = v[rho_];
        Vec3 f = u * (-0.5 * rho * norm(u) * area);
        if (added_ >= 0) {
            const double k = v[added_];
            const double mass = k * rho * area * std::sqrt(area);
            const double mass_rate = 1.5 * k * rho * std::sqrt(area) * area_rate;
            Vec3 u_rate = Vec3::load(v.subspan(vb_rate_));
            if (w_rate_ >= 0) {
                u_rate += cross(Vec3::load(v.subspan(w_rate_)), arm);
            }
            f -= u_rate * mass + u * mass_rate + cross(w, u) * mass;
        }
        f.store(v.subspan(force_body_));
        (Mat3::load(v.subspan(c_int_body_)) * f).store(v.subspan(force_));
        cross(arm, f).store(v.subspan(moment_));
        v[drag_area_] = area;
        v[time_rate_] = 1.0;
        v[stage_change_] = change;
    }

private:
    std::vector<Stage> stages_;
    int area_, fill_, exponent_, time_, rho_, vb_, w_, c_int_body_;
    int position_ = -1, cg_ = -1, added_ = -1, vb_rate_ = -1, w_rate_ = -1;
    int force_, force_body_, moment_, drag_area_, time_rate_, stage_change_;
};

class Parachute final : public ModelType {
public:
    std::string type() const override { return "parachute"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "A parachute: drag that grows from deployment (when the model becomes active) as "
               "the canopy fills, in reefed stages if given, with the air the canopy carries.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {
            {"drag_area", Shape::scalar, nullptr, "m^2",
             "The drag area CdS of the open canopy, its last stage"},
            {"fill_time", Shape::scalar, 0.0, "s",
             "How long the canopy takes to fill to its last stage, from the stage before (from "
             "deployment without reefing); zero opens it at once"},
            {"inflation_exponent", Shape::scalar, 2.0, "",
             "n in the filling curve (t / t_fill)^n: 1 grows the drag area evenly, higher "
             "values late"},
            {"position", Shape::vec3, nullptr, "m",
             "Where the risers attach, body frame, from the vehicle's reference point; the "
             "centre of mass when not set"},
            {"added_mass_coefficient", Shape::scalar, nullptr, "",
             "k in the mass of air the canopy carries, k rho CdS^(3/2); none when not set"},
        };
    }
    std::vector<OptionSpec> options() const override {
        return {{"reefing",
                 json::array(),
                 false,
                 {},
                 "Reefed stages before the canopy opens fully: a list of {\"drag_area\": ..., "
                 "\"until\": ..., \"fill_time\": ...}, each held until its \"until\" (seconds "
                 "after deployment); \"fill_time\" (default 0) is how long the stage takes to "
                 "fill from the one before"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Force of the parachute, integration frame"},
                {"force_body", Shape::vec3, "N", "Force of the parachute, body frame"},
                {"moment", Shape::vec3, "N m",
                 "Moment of the parachute about the centre of mass, body frame"},
                {"effective_drag_area", Shape::scalar, "m^2", "The drag area at this moment"},
                {"time_open_rate", Shape::scalar, "", "Rate of time_open"},
                {"stage_change", Shape::scalar, "",
                 "Changes sign where a stage of the opening begins or has filled; the "
                 "integrator stops exactly there"}};
    }
    std::vector<StateSpec> states(const json&, const std::string&) const override {
        return {{"time_open", "time_open_rate", 0.0, "s",
                 "Time since deployment: it runs while the model is active"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const std::string w = c.where() + ".reefing";
        const json& reefing = c.options().at("reefing");
        if (!reefing.is_array()) {
            throw ConfigError(w, "expected a list of stages, such as [{\"drag_area\": 2, "
                                 "\"until\": 4, \"fill_time\": 1}]");
        }
        std::vector<Stage> stages;
        double start = 0.0;
        for (std::size_t i = 0; i < reefing.size(); ++i) {
            const json& s = reefing[i];
            const std::string sw = w + "[" + std::to_string(i) + "]";
            if (!s.is_object() || !s.contains("drag_area") || !s.contains("until")) {
                throw ConfigError(sw, "expected {\"drag_area\": ..., \"until\": ...}");
            }
            for (const auto& item : s.items()) {
                if (item.key() != "drag_area" && item.key() != "until" &&
                    item.key() != "fill_time") {
                    throw ConfigError(sw, "unknown key '" + item.key() +
                                              "'; a stage has \"drag_area\", \"until\" and "
                                              "\"fill_time\"");
                }
                if (!item.value().is_number()) {
                    throw ConfigError(sw + "." + item.key(), "expected a number");
                }
            }
            Stage stage{start, s.at("drag_area").get<double>(), s.value("fill_time", 0.0)};
            const double until = s.at("until").get<double>();
            if (!(stage.area >= 0.0) || !(stage.fill >= 0.0) || !(until > start)) {
                throw ConfigError(sw, "the drag area and fill time must not be negative, and each "
                                      "stage must end after the one before");
            }
            stages.push_back(stage);
            start = until;
        }
        stages.push_back({start, std::nan(""), std::nan("")});
        return std::make_unique<ParachuteBlock>(c, std::move(stages));
    }
};

} // namespace

void register_parachute_models(ModelRegistry& registry) {
    registry.add(std::make_shared<Parachute>());
}

} // namespace flukt
