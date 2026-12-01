// An object whose orbit a two-line element set gives, propagated by SGP4/SDP4 along the run: a
// target to meet or to point at, or the published orbit to compare a simulated one with.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/models/sgp4.hpp>

#include <cmath>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>

namespace flukt {

namespace {

/// The two lines of a TLE from a model's option: a list of two strings, or three with the name
/// line first.
Sgp4 read_tle(const json& t, const std::string& where) {
    if (!t.is_array() || t.size() < 2 || t.size() > 3 || !t.back().is_string() ||
        !t[t.size() - 2].is_string()) {
        throw ConfigError(where, "expected the two lines of a TLE as a list of strings (three "
                                 "with a name line first)");
    }
    try {
        return Sgp4(t[t.size() - 2].get<std::string>(), t.back().get<std::string>());
    } catch (const ConfigError&) {
        throw;
    } catch (const Error& e) {
        throw ConfigError(where, e.what());
    }
}

class Sgp4Block final : public Block {
public:
    Sgp4Block(const ModelContext& c, const Sgp4& tle)
        : Block("model '" + c.name() + "'"), tle_(tle), frames_(c.frames()),
          offset_(tle.seconds_until(*c.frames().epoch)) {
        auto read = [&](const char* name) {
            const VarRef r = c.var(name);
            add_read(r);
            return r.offset;
        };
        auto write = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        time_ = read("time");
        position_ = read("state.position");
        velocity_ = read("state.velocity");
        c_int_fixed_ = read("frame.c_int_fixed");
        omega_ = read("frame.angular_velocity");
        c_int_body_ = read("body.c_int_body");
        inertial_ = frames_.frame == IntegrationFrame::inertial;
        out_position_ = write("position");
        out_velocity_ = write("velocity");
        relative_position_ = write("relative_position");
        relative_velocity_ = write("relative_velocity");
        direction_body_ = write("direction_body");
        range_ = write("range");
        range_rate_ = write("range_rate");
        since_ = write("time_since_epoch");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double t = v[time_];
        v[since_] = offset_ + t;
        Sgp4::State st = tle_.at((offset_ + t) / 60.0);
        if (st.error != 0) {
            fail(ctx, st.error, t);
            return;
        }
        teme_to_fixed(frames_, t, st.position, st.velocity);
        // Into the integration frame, the velocity as the vehicle's own: inertial in an inertial
        // frame, relative to the Earth in the Earth-fixed one.
        const Mat3 c = Mat3::load(v.subspan(c_int_fixed_));
        const Vec3 r = c * st.position;
        Vec3 u = c * st.velocity;
        if (inertial_) {
            u += cross(Vec3::load(v.subspan(omega_)), r);
        }
        const Vec3 dr = r - Vec3::load(v.subspan(position_));
        const Vec3 dv = u - Vec3::load(v.subspan(velocity_));
        const double range = norm(dr);
        r.store(v.subspan(out_position_));
        u.store(v.subspan(out_velocity_));
        dr.store(v.subspan(relative_position_));
        dv.store(v.subspan(relative_velocity_));
        const Vec3 d = range > 0.0 ? dr / range : Vec3{};
        transpose_times(Mat3::load(v.subspan(c_int_body_)), d).store(v.subspan(direction_body_));
        v[range_] = range;
        v[range_rate_] = range > 0.0 ? dot(dr, dv) / range : 0.0;
    }

private:
    void fail(EvalContext& ctx, int error, double t) const {
        constexpr double nan = std::numeric_limits<double>::quiet_NaN();
        const std::span<double> v = ctx.values;
        for (int slot : {out_position_, out_velocity_, relative_position_, relative_velocity_,
                         direction_body_}) {
            for (int i = 0; i < 3; ++i) {
                v[slot + i] = nan;
            }
        }
        v[range_] = nan;
        v[range_rate_] = nan;
        if (ctx.error == nullptr || !ctx.error->empty()) {
            return;
        }
        char text[64];
        std::snprintf(text, sizeof text, " at t = %.6g s", t);
        *ctx.error = label() + ": " + Sgp4::error_text(error) + text;
    }

    Sgp4 tle_;
    FrameSetup frames_;
    double offset_;
    bool inertial_ = true;
    int time_, position_, velocity_, c_int_fixed_, omega_, c_int_body_;
    int out_position_, out_velocity_, relative_position_, relative_velocity_, direction_body_;
    int range_, range_rate_, since_;
};

class Sgp4Model final : public ModelType {
public:
    std::string type() const override { return "sgp4"; }
    ModelRole role() const override { return ModelRole::other; }
    std::string description() const override {
        return "An object whose orbit a two-line element set (TLE) gives, propagated by "
               "SGP4/SDP4: its position and velocity, and where it is from the vehicle.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override { return {}; }
    std::vector<OptionSpec> options() const override {
        return {{"tle", nullptr, true, {},
                 "The two lines of the TLE, as a list of strings (three with a name line first)"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"position", Shape::vec3, "m", "The object's position, integration frame"},
                {"velocity", Shape::vec3, "m/s",
                 "The object's velocity, as the vehicle's state.velocity (inertial in an inertial "
                 "integration frame)"},
                {"relative_position", Shape::vec3, "m",
                 "From the vehicle to the object, integration frame"},
                {"relative_velocity", Shape::vec3, "m/s",
                 "The object's velocity minus the vehicle's, integration frame"},
                {"direction_body", Shape::vec3, "",
                 "Unit vector from the vehicle to the object, body frame"},
                {"range", Shape::scalar, "m", "Distance from the vehicle to the object"},
                {"range_rate", Shape::scalar, "m/s", "Rate of the range"},
                {"time_since_epoch", Shape::scalar, "s", "Time since the TLE's epoch"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (f.flat() || !f.body.earth() || !f.epoch || !f.orientation) {
            throw ConfigError(where, "sgp4 needs the Earth as the central body and the date: "
                                     "set run.epoch");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const Sgp4 tle = read_tle(c.options().at("tle"), c.where() + ".tle");
        return std::make_unique<Sgp4Block>(c, tle);
    }
};

} // namespace

void register_tle_models(ModelRegistry& registry) {
    registry.add(std::make_shared<Sgp4Model>());
}

} // namespace flukt
