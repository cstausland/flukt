#include "builtin_blocks.hpp"

#include <flukt/frames/earth.hpp>
#include <flukt/frames/geodesic.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/quat.hpp>
#include <flukt/models/physics.hpp>
#include <flukt/models/terrain.hpp>
#include <flukt/time/time.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace flukt::detail {

namespace {

int offset(const VariableTable& vars, std::string_view name) {
    return vars.resolve(name, "").offset;
}

/// Small helper for declaring reads and writes by name.
class BuiltinBlock : public Block {
protected:
    BuiltinBlock(std::string label, const VariableTable& vars)
        : Block(std::move(label)), vars_(&vars) {}
    int in(std::string_view name) {
        add_read(vars_->resolve(name, ""));
        return offset(*vars_, name);
    }
    int out(std::string_view name) {
        add_write(vars_->resolve(name, ""));
        return offset(*vars_, name);
    }

private:
    const VariableTable* vars_;
};

/// The Earth's orientation on the integration path: only what the equations of motion need.
/// The inertial frame's matrix (when it equals frame.c_int_fixed) and the rotation angle have
/// their own blocks, evaluated only when something reads them.
class OrientationBlock final : public BuiltinBlock {
public:
    OrientationBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the orientation of the central body", vars), frames_(f),
          inertial_(f.frame == IntegrationFrame::inertial), varying_(!f.constant_rotation()) {
        time_ = in("time");
        // In an inertial integration frame the two matrices are the same.
        matrix_ = out(inertial_ ? "frame.c_int_fixed" : "frame.c_inertial_fixed");
        if (varying_) {
            omega_ = out("frame.angular_velocity");
            omega_rate_ = out("frame.angular_acceleration");
        }
        set_memory_size(f.orientation->memory_size());
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        if (!varying_) {
            frames_.orientation->at(v[time_], {}).c_inertial_fixed.store(v.subspan(matrix_));
            return;
        }
        const IntegrationFrameMotion m = integration_frame_motion(frames_, v[time_], memory(ctx));
        m.inertial.c_inertial_fixed.store(v.subspan(matrix_));
        m.omega.store(v.subspan(omega_));
        m.omega_rate.store(v.subspan(omega_rate_));
    }

private:
    FrameSetup frames_;
    bool inertial_, varying_;
    int time_, matrix_, omega_ = -1, omega_rate_ = -1;
};

/// frame.c_inertial_fixed in an inertial integration frame, where it is frame.c_int_fixed.
class InertialMatrixBlock final : public BuiltinBlock {
public:
    explicit InertialMatrixBlock(const VariableTable& vars)
        : BuiltinBlock("the orientation relative to the inertial frame", vars) {
        in_ = in("frame.c_int_fixed");
        out_ = out("frame.c_inertial_fixed");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<const double> in = ctx.values.subspan(in_, 9);
        std::copy(in.begin(), in.end(), ctx.values.subspan(out_, 9).begin());
    }

private:
    int in_, out_;
};

/// frame.rotation_angle, reduced to [0, 2 pi).
class RotationAngleBlock final : public BuiltinBlock {
public:
    RotationAngleBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the rotation angle of the central body", vars),
          orientation_(f.orientation) {
        time_ = in("time");
        out_ = out("frame.rotation_angle");
    }
    void evaluate(EvalContext& ctx) const override {
        constexpr double two_pi = 2.0 * std::numbers::pi;
        const double angle = std::fmod(orientation_->rotation_angle(ctx.values[time_]), two_pi);
        ctx.values[out_] = angle < 0.0 ? angle + two_pi : angle;
    }

private:
    std::shared_ptr<const BodyOrientation> orientation_;
    int time_, out_;
};

class InertialStateBlock final : public BuiltinBlock {
public:
    InertialStateBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the inertial position and velocity", vars),
          fixed_(!f.flat() && f.frame == IntegrationFrame::fixed) {
        pos_ = in("state.position");
        vel_ = in("state.velocity");
        if (fixed_) {
            c_ = in("frame.c_inertial_fixed");
            omega_ = in("frame.angular_velocity");
        }
        out_pos_ = out("inertial.position");
        out_vel_ = out("inertial.velocity");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 r = Vec3::load(v.subspan(pos_));
        const Vec3 vel = Vec3::load(v.subspan(vel_));
        if (!fixed_) {
            r.store(v.subspan(out_pos_));
            vel.store(v.subspan(out_vel_));
            return;
        }
        const Mat3 c = Mat3::load(v.subspan(c_));
        (c * r).store(v.subspan(out_pos_));
        (c * (vel + cross(Vec3::load(v.subspan(omega_)), r))).store(v.subspan(out_vel_));
    }

private:
    bool fixed_;
    int pos_, vel_, c_ = -1, omega_ = -1, out_pos_, out_vel_;
};

class AttitudeAnglesBlock final : public BuiltinBlock {
public:
    AttitudeAnglesBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the attitude relative to the orbit and to inertial space", vars),
          fixed_(!f.flat() && f.frame == IntegrationFrame::fixed), flat_(f.flat()) {
        c_body_ = in("body.c_int_body");
        if (fixed_) {
            c_inertial_ = in("frame.c_inertial_fixed");
        }
        if (!flat_) {
            r_ = in("inertial.position");
            v_ = in("inertial.velocity");
            lvlh_yaw_ = out("body.lvlh_yaw");
            lvlh_pitch_ = out("body.lvlh_pitch");
            lvlh_roll_ = out("body.lvlh_roll");
        }
        yaw_ = out("body.inertial_yaw");
        pitch_ = out("body.inertial_pitch");
        roll_ = out("body.inertial_roll");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Mat3 c = Mat3::load(v.subspan(c_body_)); // inertial frame <- body
        if (fixed_) {
            c = Mat3::load(v.subspan(c_inertial_)) * c;
        }
        const EulerAngles e = to_euler(c);
        v[yaw_] = e.yaw;
        v[pitch_] = e.pitch;
        v[roll_] = e.roll;
        if (flat_) {
            return;
        }
        const Vec3 r = Vec3::load(v.subspan(r_));
        const Vec3 h = cross(r, Vec3::load(v.subspan(v_)));
        const Vec3 z = r * (-1.0 / norm(r));
        const Vec3 y = h * (-1.0 / norm(h));
        const Mat3 c_inertial_lvlh = Mat3::from_columns(cross(y, z), y, z);
        const EulerAngles l = to_euler(transpose(c_inertial_lvlh) * c);
        v[lvlh_yaw_] = l.yaw;
        v[lvlh_pitch_] = l.pitch;
        v[lvlh_roll_] = l.roll;
    }

private:
    bool fixed_, flat_;
    int c_body_, c_inertial_ = -1, r_ = -1, v_ = -1;
    int lvlh_yaw_ = -1, lvlh_pitch_ = -1, lvlh_roll_ = -1, yaw_, pitch_, roll_;
};

class FixedVelocityBlock final : public BuiltinBlock {
public:
    explicit FixedVelocityBlock(const VariableTable& vars)
        : BuiltinBlock("the velocity in body-fixed components", vars) {
        rel_ = in("geo.velocity_relative");
        c_ = in("frame.c_int_fixed");
        out_ = out("geo.velocity_fixed");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        transpose_times(Mat3::load(v.subspan(c_)), Vec3::load(v.subspan(rel_))).store(v.subspan(out_));
    }

private:
    int rel_, c_, out_;
};

/// The dates in UTC, TAI, TT and UT1; or, with `tdb`, in TDB alone, which is computed from a
/// long series and so only when it is needed.
class DateBlock final : public BuiltinBlock {
public:
    DateBlock(const VariableTable& vars, const FrameSetup& f, bool tdb)
        : BuiltinBlock(tdb ? "the date in TDB" : "the date in UTC, TAI, TT and UT1", vars),
          tai0_(f.epoch->tai), orientation_(f.orientation) {
        time_ = in("time");
        if (tdb) {
            tdb_ = out("time.mjd_tdb");
            return;
        }
        utc_ = out("time.mjd_utc");
        tai_ = out("time.mjd_tai");
        tt_ = out("time.mjd_tt");
        ut1_ = out("time.mjd_ut1");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double t = v[time_];
        const JulianDate tai = tai0_.plus_seconds(t);
        if (tdb_ >= 0) {
            v[tdb_] = from_tai(tai, TimeScale::tdb).mjd();
            return;
        }
        v[tai_] = tai.mjd();
        // The conversion cannot fail for dates after 1960, which the epoch guarantees; a run
        // that goes back before it gets NaN.
        try {
            v[utc_] = from_tai(tai, TimeScale::utc).mjd();
        } catch (...) {
            v[utc_] = std::nan("");
        }
        v[tt_] = from_tai(tai, TimeScale::tt).mjd();
        const double ut1_minus_tai = orientation_ ? orientation_->ut1_minus_tai(t) : 0.0;
        v[ut1_] = tai.plus_seconds(ut1_minus_tai).mjd();
    }

private:
    JulianDate tai0_;
    std::shared_ptr<const BodyOrientation> orientation_;
    int time_, utc_ = -1, tai_ = -1, tt_ = -1, tdb_ = -1, ut1_ = -1;
};

/// The UTC calendar date and the time of day. On a day that ends with a leap second, the day
/// has 86401 seconds.
class CalendarBlock final : public BuiltinBlock {
public:
    CalendarBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the calendar date in UTC", vars), epoch_(*f.epoch),
          scales_(f.epoch->scales) {
        time_ = in("time");
        year_ = out("time.year");
        month_ = out("time.month");
        day_ = out("time.day");
        day_of_year_ = out("time.day_of_year");
        seconds_ = out("time.seconds_of_day");
        // The day and its length, kept so that the leap seconds are looked up once a day.
        set_memory_size(3);
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        JulianDate utc = epoch_.utc;
        double length = 86400.0;
        try {
            utc = scales_ ? from_tai(epoch_.tai.plus_seconds(v[time_]), TimeScale::utc)
                          : epoch_.utc.plus_seconds(v[time_]);
            // The whole day and its fraction, from the two parts without losing digits.
            const double a = utc.day - 2400000.5;
            const double whole = std::floor(a + utc.fraction);
            const double fraction = std::clamp((a - whole) + utc.fraction, 0.0, 1.0);
            if (scales_) {
                double* m = memory(ctx).data();
                if (m != nullptr && m[0] == 1.0 && m[1] == whole) {
                    length = m[2];
                } else {
                    const JulianDate midnight{2400000.5 + whole, 0.0};
                    length = 86400.0 + tai_minus_utc(midnight.plus_seconds(86400.0)) -
                             tai_minus_utc(midnight);
                    if (m != nullptr) {
                        m[0] = 1.0;
                        m[1] = whole;
                        m[2] = length;
                    }
                }
            }
            const CivilDate c = civil_from_mjd(static_cast<long>(whole));
            v[year_] = c.year;
            v[month_] = c.month;
            v[day_] = c.day;
            v[day_of_year_] = day_of_year(c) + fraction;
            v[seconds_] = fraction * length;
        } catch (...) {
            // Before 1960, where UTC is not defined.
            for (int slot : {year_, month_, day_, day_of_year_, seconds_}) {
                v[slot] = nan;
            }
        }
    }
    void time_breakpoints(int /*time_slot*/, int /*phase_time_slot*/, std::vector<double>& absolute,
                          std::vector<double>& /*relative*/) const override {
        // The date changes at each UTC midnight: for ten years from the epoch.
        const auto first = static_cast<long>(std::floor(epoch_.utc.mjd()));
        for (long d = first + 1; d <= first + 3653; ++d) {
            const JulianDate midnight{2400000.5 + static_cast<double>(d), 0.0};
            absolute.push_back(scales_
                                   ? to_tai({midnight, TimeScale::utc}).seconds_since(epoch_.tai)
                                   : midnight.seconds_since(epoch_.utc));
        }
    }

private:
    Epoch epoch_;
    bool scales_;
    int time_, year_, month_, day_, day_of_year_, seconds_;
};

class PositionBlock final : public BuiltinBlock {
public:
    PositionBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the position over the central body", vars), flat_(f.flat()),
          ellipsoid_(f.body.ellipsoid) {
        pos_ = in("state.position");
        rotating_ = !f.flat() && f.frame == IntegrationFrame::inertial;
        if (rotating_) {
            c_int_fixed_ = in("frame.c_int_fixed");
        }
        fixed_ = out("geo.position_fixed");
        alt_ = out("geo.altitude");
        if (!flat_) {
            lat_ = out("geo.latitude");
            lon_ = out("geo.longitude");
        } else {
            north_ = out("geo.north");
            east_ = out("geo.east");
        }
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 r = Vec3::load(v.subspan(pos_));
        if (rotating_) {
            r = transpose_times(Mat3::load(v.subspan(c_int_fixed_)), r);
        }
        r.store(v.subspan(fixed_));
        if (flat_) {
            v[alt_] = -r.z;
            v[north_] = r.x;
            v[east_] = r.y;
            return;
        }
        const Geodetic g = fixed_to_geodetic(r, ellipsoid_);
        v[alt_] = g.altitude;
        v[lat_] = g.latitude;
        v[lon_] = g.longitude;
    }

private:
    bool flat_;
    bool rotating_ = false;
    Ellipsoid ellipsoid_;
    int pos_, c_int_fixed_ = -1, fixed_, alt_, lat_ = -1, lon_ = -1, north_ = -1, east_ = -1;
};

/// The ground under the vehicle: geo.terrain_height and geo.height_above_terrain.
class TerrainBlock final : public BuiltinBlock {
public:
    TerrainBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the terrain under the vehicle", vars), flat_(f.flat()),
          terrain_(f.terrain ? f.terrain : std::make_shared<const Terrain>()) {
        alt_ = in("geo.altitude");
        if (!terrain_->constant()) {
            first_ = in(flat_ ? "geo.north" : "geo.latitude");
            second_ = in(flat_ ? "geo.east" : "geo.longitude");
        }
        height_ = out("geo.terrain_height");
        above_ = out("geo.height_above_terrain");
        set_cache_size(terrain_->cache_size());
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        double h = 0.0;
        if (first_ < 0) {
            h = terrain_->at(0.0, 0.0, {}).height;
        } else {
            const Terrain::Height t = terrain_->at(v[first_], v[second_], cache(ctx));
            if (t.outside && ctx.diagnostics != nullptr) {
                ctx.diagnostics->report_outside(this);
            }
            h = t.height;
        }
        v[height_] = h;
        v[above_] = v[alt_] - h;
    }
    std::string explain_outside(std::span<const double> v, const VariableTable&) const override {
        if (flat_) {
            return "the terrain (run.terrain) was looked up outside its table, at " +
                   std::to_string(v[first_]) + " m north and " + std::to_string(v[second_]) +
                   " m east";
        }
        constexpr double deg = 180.0 / std::numbers::pi;
        return "the terrain (run.terrain) was looked up outside its table, at latitude " +
               std::to_string(v[first_] * deg) + " deg and longitude " +
               std::to_string(v[second_] * deg) + " deg";
    }

private:
    bool flat_;
    std::shared_ptr<const Terrain> terrain_;
    int alt_, height_, above_, first_ = -1, second_ = -1;
};

class LocalFrameBlock final : public BuiltinBlock {
public:
    explicit LocalFrameBlock(const VariableTable& vars)
        : BuiltinBlock("the local north-east-down frame", vars) {
        lat_ = in("geo.latitude");
        lon_ = in("geo.longitude");
        c_int_fixed_ = in("frame.c_int_fixed");
        out_ = out("frame.c_int_ned");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        (Mat3::load(v.subspan(c_int_fixed_)) * c_fixed_ned(v[lat_], v[lon_])).store(v.subspan(out_));
    }

private:
    int lat_, lon_, c_int_fixed_, out_;
};

class RelativeVelocityBlock final : public BuiltinBlock {
public:
    RelativeVelocityBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the surface-relative velocity", vars),
          rotating_(!f.flat() && f.frame == IntegrationFrame::inertial) {
        vel_ = in("state.velocity");
        if (rotating_) {
            pos_ = in("state.position");
            omega_ = in("frame.angular_velocity");
        }
        out_ = out("geo.velocity_relative");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 rel = Vec3::load(v.subspan(vel_));
        if (rotating_) {
            rel -= cross(Vec3::load(v.subspan(omega_)), Vec3::load(v.subspan(pos_)));
        }
        rel.store(v.subspan(out_));
    }

private:
    bool rotating_;
    int vel_, pos_ = -1, omega_ = -1, out_;
};

class FlightAnglesBlock final : public BuiltinBlock {
public:
    explicit FlightAnglesBlock(const VariableTable& vars)
        : BuiltinBlock("the flight path angles", vars) {
        rel_ = in("geo.velocity_relative");
        c_int_ned_ = in("frame.c_int_ned");
        ned_ = out("geo.velocity_ned");
        speed_ = out("geo.speed");
        fpa_ = out("geo.flight_path_angle");
        heading_ = out("geo.heading");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 rel = Vec3::load(v.subspan(rel_));
        const Vec3 ned = transpose_times(Mat3::load(v.subspan(c_int_ned_)), rel);
        ned.store(v.subspan(ned_));
        v[speed_] = norm(rel);
        v[fpa_] = std::atan2(-ned.z, std::hypot(ned.x, ned.y));
        v[heading_] = std::atan2(ned.y, ned.x);
    }

private:
    int rel_, c_int_ned_, ned_, speed_, fpa_, heading_;
};

class AirDataBlock final : public BuiltinBlock {
public:
    AirDataBlock(const VariableTable& vars, const FrameSetup& f, bool wind,
                 const std::vector<VarRef>& gusts)
        : BuiltinBlock("the air data computation", vars) {
        // Gusts and turbulence move the air on top of the wind.
        for (const VarRef& g : gusts) {
            add_read(g);
            gusts_.push_back(g.offset);
        }
        // Without rotation the surface-relative velocity is the state velocity itself.
        const bool rotating = !f.flat() && f.frame == IntegrationFrame::inertial;
        rel_ = in(rotating ? "geo.velocity_relative" : "state.velocity");
        if (wind) {
            wind_ = in("wind.velocity");
        }
        rho_ = in("atmosphere.density");
        a_ = in("atmosphere.speed_of_sound");
        vel_ = out("aero.velocity");
        speed_ = out("aero.airspeed");
        mach_ = out("aero.mach");
        q_ = out("aero.dynamic_pressure");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 air = Vec3::load(v.subspan(rel_));
        if (wind_ >= 0) {
            air -= Vec3::load(v.subspan(wind_));
        }
        for (const int g : gusts_) {
            air -= Vec3::load(v.subspan(g));
        }
        const double speed = norm(air);
        air.store(v.subspan(vel_));
        v[speed_] = speed;
        const double a = v[a_];
        v[mach_] = a > 0.0 ? speed / a : 0.0;
        v[q_] = 0.5 * v[rho_] * speed * speed;
    }

private:
    int rel_, rho_, a_, vel_, speed_, mach_, q_;
    int wind_ = -1;
    std::vector<int> gusts_;
};

/// The body's rotation relative to the air: relative to the central body, less the rotation of
/// the air in turbulence (given in the integration frame).
class AirRatesBlock final : public BuiltinBlock {
public:
    AirRatesBlock(const VariableTable& vars, const std::vector<VarRef>& gusts)
        : BuiltinBlock("the rotation relative to the air", vars) {
        earth_ = in("body.angular_velocity_earth");
        if (!gusts.empty()) {
            c_int_body_ = in("body.c_int_body");
        }
        for (const VarRef& g : gusts) {
            add_read(g);
            gusts_.push_back(g.offset);
        }
        out_ = out("aero.angular_velocity");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 w = Vec3::load(v.subspan(earth_));
        if (!gusts_.empty()) {
            Vec3 air{};
            for (const int g : gusts_) {
                air += Vec3::load(v.subspan(g));
            }
            w -= transpose_times(Mat3::load(v.subspan(c_int_body_)), air);
        }
        w.store(v.subspan(out_));
    }

private:
    int earth_, out_;
    int c_int_body_ = -1;
    std::vector<int> gusts_;
};

class BodyAxisBlock final : public BuiltinBlock {
public:
    BodyAxisBlock(const VariableTable& vars, AttitudeRule rule)
        : BuiltinBlock("the three-degree-of-freedom attitude rule", vars) {
        if (rule == AttitudeRule::command) {
            pitch_ = in("motion.pitch_command");
            yaw_ = in("motion.yaw_command");
            c_int_ned_ = in("frame.c_int_ned");
        } else if (rule != AttitudeRule::launch) {
            ref_ = in(rule == AttitudeRule::air_velocity     ? "aero.velocity"
                      : rule == AttitudeRule::earth_velocity ? "geo.velocity_relative"
                                                             : "state.velocity");
        }
        if (rule == AttitudeRule::air_velocity) {
            speed_ = in("aero.airspeed"); // already computed; saves a square root
        }
        c_int_fixed_ = in("frame.c_int_fixed");
        launch_dir_ = in("launch.direction_fixed");
        out_ = out("body.x_axis");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        if (pitch_ >= 0) {
            // Commanded pitch above the local horizon and yaw clockwise from north.
            const double p = v[pitch_], y = v[yaw_];
            const Vec3 ned{std::cos(p) * std::cos(y), std::cos(p) * std::sin(y), -std::sin(p)};
            (Mat3::load(v.subspan(c_int_ned_)) * ned).store(v.subspan(out_));
            return;
        }
        if (ref_ >= 0) {
            const Vec3 ref = Vec3::load(v.subspan(ref_));
            const double n = speed_ >= 0 ? v[speed_] : norm(ref);
            if (n > 0.0) {
                (ref / n).store(v.subspan(out_));
                return;
            }
        }
        // Without speed, or by rule: along the launch direction, which turns with the body.
        normalized(Mat3::load(v.subspan(c_int_fixed_)) * Vec3::load(v.subspan(launch_dir_))).store(v.subspan(out_));
    }

private:
    int ref_ = -1, speed_ = -1, c_int_fixed_, launch_dir_, out_;
    int pitch_ = -1, yaw_ = -1, c_int_ned_ = -1;
};

class BodyFrameBlock final : public BuiltinBlock {
public:
    explicit BodyFrameBlock(const VariableTable& vars) : BuiltinBlock("the body frame", vars) {
        x_ = in("body.x_axis");
        c_int_ned_ = in("frame.c_int_ned");
        out_ = out("body.c_int_body");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c_int_ned = Mat3::load(v.subspan(c_int_ned_));
        const Vec3 x = Vec3::load(v.subspan(x_));
        const Vec3 down = c_int_ned.column(2);
        Vec3 y = cross(down, x);
        const double ny = norm(y);
        y = ny > 1e-9 ? y / ny : c_int_ned.column(1);
        Mat3::from_columns(x, y, cross(x, y)).store(v.subspan(out_));
    }

private:
    int x_, c_int_ned_, out_;
};

class EomBlock final : public BuiltinBlock {
public:
    EomBlock(const VariableTable& vars, const FrameSetup& f, const std::vector<VarRef>& forces,
             bool gravity, const std::vector<VarRef>& accelerations, MotionKind motion,
             const std::string& label)
        : BuiltinBlock(label, vars), rotating_(!f.flat() && f.frame == IntegrationFrame::fixed),
          transport_(!f.flat() && f.frame == IntegrationFrame::inertial), motion_(motion),
          varying_(!f.constant_rotation()) {
        for (const VarRef& r : forces) {
            forces_.push_back(r.offset);
            add_read(r);
        }
        if (!forces_.empty()) {
            mass_ = in("vehicle.mass");
        }
        if (gravity) {
            gravity_ = in("gravity.acceleration");
        }
        for (const VarRef& r : accelerations) {
            accelerations_.push_back(r.offset);
            add_read(r);
        }
        if (rotating_ || motion_ != MotionKind::free) {
            pos_ = in("state.position");
            vel_ = in("state.velocity");
        }
        if (rotating_ || (transport_ && motion_ != MotionKind::free)) {
            omega_ = in("frame.angular_velocity");
            if (varying_) {
                omega_rate_ = in("frame.angular_acceleration");
            }
        }
        if (motion_ != MotionKind::free) {
            c_int_fixed_ = in("frame.c_int_fixed");
            direction_ = in("launch.direction_fixed");
        }
        acc_ = out("motion.acceleration");
        sf_ = out("motion.specific_force");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 f{};
        for (int o : forces_) {
            f += Vec3::load(v.subspan(o));
        }
        const Vec3 specific = forces_.empty() ? Vec3{} : f / v[mass_];
        Vec3 a = specific;
        if (gravity_ >= 0) {
            a += Vec3::load(v.subspan(gravity_));
        }
        for (int o : accelerations_) {
            a += Vec3::load(v.subspan(o));
        }
        if (rotating_) {
            // Coriolis, centrifugal and, when the rotation changes, Euler terms.
            const Vec3 w = Vec3::load(v.subspan(omega_));
            const Vec3 r = Vec3::load(v.subspan(pos_));
            const Vec3 vel = Vec3::load(v.subspan(vel_));
            a -= 2.0 * cross(w, vel) + cross(w, cross(w, r));
            if (omega_rate_ >= 0) {
                a -= cross(Vec3::load(v.subspan(omega_rate_)), r);
            }
        }
        if (motion_ != MotionKind::free) {
            // Work with the motion relative to the central body. In an inertial frame the
            // transport terms are removed first and added back after the projection.
            const Vec3 w = transport_ ? Vec3::load(v.subspan(omega_)) : Vec3{};
            const Vec3 r = Vec3::load(v.subspan(pos_));
            const Vec3 v_rel = Vec3::load(v.subspan(vel_)) - cross(w, r);
            Vec3 transport = 2.0 * cross(w, v_rel) + cross(w, cross(w, r));
            if (transport_ && omega_rate_ >= 0) {
                transport += cross(Vec3::load(v.subspan(omega_rate_)), r);
            }
            const Vec3 a_rel = a - transport;
            Vec3 constrained{};
            if (motion_ == MotionKind::rail) {
                const Vec3 d =
                    normalized(Mat3::load(v.subspan(c_int_fixed_)) * Vec3::load(v.subspan(direction_)));
                const double along = dot(a_rel, d);
                // Held by the launcher until the forces push the body forwards.
                if (dot(v_rel, d) > 0.0 || along > 0.0) {
                    constrained = along * d;
                }
            }
            a = constrained + transport;
        }
        a.store(v.subspan(acc_));
        specific.store(v.subspan(sf_));
    }

private:
    bool rotating_, transport_;
    MotionKind motion_;
    bool varying_;
    std::vector<int> forces_, accelerations_;
    int mass_ = -1, gravity_ = -1, pos_ = -1, vel_ = -1, acc_, sf_;
    int c_int_fixed_ = -1, direction_ = -1, omega_ = -1, omega_rate_ = -1;
};

class QuaternionAttitudeBlock final : public BuiltinBlock {
public:
    explicit QuaternionAttitudeBlock(const VariableTable& vars)
        : BuiltinBlock("the attitude from the quaternion", vars) {
        q_ = in("state.attitude");
        c_ = out("body.c_int_body");
        x_ = out("body.x_axis");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c = to_matrix(normalized(Quat::load(v.subspan(q_))));
        c.store(v.subspan(c_));
        c.column(0).store(v.subspan(x_));
    }

private:
    int q_, c_, x_;
};

class EarthRateBlock final : public BuiltinBlock {
public:
    EarthRateBlock(const VariableTable& vars, const FrameSetup&)
        : BuiltinBlock("the rotation relative to the central body", vars) {
        w_ = in("state.angular_velocity");
        c_ = in("body.c_int_body");
        omega_ = in("frame.angular_velocity");
        out_ = out("body.angular_velocity_earth");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 earth = transpose_times(Mat3::load(v.subspan(c_)), Vec3::load(v.subspan(omega_)));
        (Vec3::load(v.subspan(w_)) - earth).store(v.subspan(out_));
    }

private:
    int w_, c_, omega_, out_;
};

class EulerBlock final : public BuiltinBlock {
public:
    explicit EulerBlock(const VariableTable& vars) : BuiltinBlock("the Euler angles", vars) {
        c_body_ = in("body.c_int_body");
        c_ned_ = in("frame.c_int_ned");
        yaw_ = out("body.yaw");
        pitch_ = out("body.pitch");
        roll_ = out("body.roll");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c_ned_body = transpose(Mat3::load(v.subspan(c_ned_))) * Mat3::load(v.subspan(c_body_));
        const EulerAngles e = to_euler(c_ned_body);
        v[yaw_] = e.yaw;
        v[pitch_] = e.pitch;
        v[roll_] = e.roll;
    }

private:
    int c_body_, c_ned_, yaw_, pitch_, roll_;
};

class AeroAnglesBlock final : public BuiltinBlock {
public:
    explicit AeroAnglesBlock(const VariableTable& vars)
        : BuiltinBlock("the aerodynamic angles", vars) {
        vel_ = in("aero.velocity");
        c_ = in("body.c_int_body");
        body_ = out("aero.velocity_body");
        alpha_ = out("aero.alpha");
        beta_ = out("aero.beta");
        total_ = out("aero.alpha_total");
        roll_ = out("aero.roll_angle");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 b = transpose_times(Mat3::load(v.subspan(c_)), Vec3::load(v.subspan(vel_)));
        b.store(v.subspan(body_));
        const double speed = norm(b);
        v[alpha_] = std::atan2(b.z, b.x);
        v[beta_] = speed > 0.0 ? std::asin(std::clamp(b.y / speed, -1.0, 1.0)) : 0.0;
        v[total_] = std::atan2(std::hypot(b.y, b.z), b.x);
        v[roll_] = std::atan2(b.y, b.z);
    }

private:
    int vel_, c_, body_, alpha_, beta_, total_, roll_;
};

class AirspeedsBlock final : public BuiltinBlock {
public:
    explicit AirspeedsBlock(const VariableTable& vars)
        : BuiltinBlock("the equivalent and calibrated airspeeds", vars) {
        speed_ = in("aero.airspeed");
        mach_ = in("aero.mach");
        rho_ = in("atmosphere.density");
        p_ = in("atmosphere.pressure");
        eas_ = out("aero.equivalent_airspeed");
        cas_ = out("aero.calibrated_airspeed");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        v[eas_] = equivalent_airspeed(v[speed_], v[rho_]);
        v[cas_] = calibrated_airspeed(v[mach_], v[p_]);
    }

private:
    int speed_, mach_, rho_, p_, eas_, cas_;
};

/// The rates of the airspeed and the aerodynamic angles. The air-relative velocity in the
/// integration frame is v - w x r - wind (inertial frame) or v - wind (body-fixed or flat
/// frame), with the wind fixed relative to the ground; its rate there follows from the
/// acceleration, and in the body frame from the body's rotation relative to the integration
/// frame.
class AeroRatesBlock final : public BuiltinBlock {
public:
    AeroRatesBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the rates of the air data", vars),
          inertial_(!f.flat() && f.frame == IntegrationFrame::inertial),
          fixed_(!f.flat() && f.frame == IntegrationFrame::fixed) {
        acc_ = in("motion.acceleration");
        body_ = in("aero.velocity_body");
        c_ = in("body.c_int_body");
        w_body_ = in("state.angular_velocity");
        if (inertial_ || fixed_) {
            omega_ = in("frame.angular_velocity");
        }
        if (inertial_) {
            pos_ = in("state.position");
            vel_ = in("state.velocity");
            air_ = in("aero.velocity");
            rel_ = in("geo.velocity_relative");
            if (!f.constant_rotation()) {
                omega_rate_ = in("frame.angular_acceleration");
            }
        }
        speed_rate_ = out("aero.airspeed_rate");
        alpha_rate_ = out("aero.alpha_rate");
        beta_rate_ = out("aero.beta_rate");
        body_rate_ = out("aero.velocity_body_rate");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c = Mat3::load(v.subspan(c_));
        Vec3 rate = Vec3::load(v.subspan(acc_));     // of the air-relative velocity, integration frame
        Vec3 w_rel = Vec3::load(v.subspan(w_body_)); // body rotation relative to the integration frame
        if (inertial_) {
            // d/dt (v - w x r - wind) with d(wind)/dt = w x wind, and wind = v_rel - v_air.
            const Vec3 w = Vec3::load(v.subspan(omega_));
            const Vec3 wind = Vec3::load(v.subspan(rel_)) - Vec3::load(v.subspan(air_));
            rate -= cross(w, Vec3::load(v.subspan(vel_)) + wind);
            if (omega_rate_ >= 0) {
                rate -= cross(Vec3::load(v.subspan(omega_rate_)), Vec3::load(v.subspan(pos_)));
            }
        } else if (fixed_) {
            w_rel -= transpose_times(c, Vec3::load(v.subspan(omega_)));
        }
        const Vec3 b = Vec3::load(v.subspan(body_));
        const Vec3 b_rate = transpose_times(c, rate) - cross(w_rel, b);
        b_rate.store(v.subspan(body_rate_));
        const double speed = norm(b);
        const double uw2 = b.x * b.x + b.z * b.z;
        if (speed > 0.0) {
            const double speed_rate = dot(b, b_rate) / speed;
            v[speed_rate_] = speed_rate;
            v[alpha_rate_] = uw2 > 0.0 ? (b.x * b_rate.z - b.z * b_rate.x) / uw2 : 0.0;
            v[beta_rate_] =
                uw2 > 0.0 ? (b_rate.y * speed - b.y * speed_rate) / (speed * std::sqrt(uw2)) : 0.0;
        } else {
            v[speed_rate_] = norm(b_rate);
            v[alpha_rate_] = 0.0;
            v[beta_rate_] = 0.0;
        }
    }

private:
    bool inertial_, fixed_;
    int acc_, body_, c_, w_body_, speed_rate_, alpha_rate_, beta_rate_, body_rate_;
    int omega_ = -1, omega_rate_ = -1, pos_ = -1, vel_ = -1, air_ = -1, rel_ = -1;
};

/// The rate of the body-frame components of the rotation relative to the air: with C the
/// attitude and W the central body's rotation (integration frame), w_air = w - C^T W, whose rate
/// is dw/dt + w x C^T W - C^T dW/dt. The air's rotation in turbulence is held.
class AeroAngularAccelerationBlock final : public BuiltinBlock {
public:
    AeroAngularAccelerationBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the angular acceleration relative to the air", vars) {
        accel_ = in("motion.angular_acceleration");
        if (!f.flat()) {
            w_ = in("state.angular_velocity");
            c_ = in("body.c_int_body");
            omega_ = in("frame.angular_velocity");
            if (!f.constant_rotation()) {
                omega_rate_ = in("frame.angular_acceleration");
            }
        }
        out_ = out("aero.angular_acceleration");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 a = Vec3::load(v.subspan(accel_));
        if (omega_ >= 0) {
            const Mat3 c = Mat3::load(v.subspan(c_));
            a += cross(Vec3::load(v.subspan(w_)), transpose_times(c, Vec3::load(v.subspan(omega_))));
            if (omega_rate_ >= 0) {
                a -= transpose_times(c, Vec3::load(v.subspan(omega_rate_)));
            }
        }
        a.store(v.subspan(out_));
    }

private:
    int accel_, out_;
    int w_ = -1, c_ = -1, omega_ = -1, omega_rate_ = -1;
};

class RotationBlock6dof final : public BuiltinBlock {
public:
    RotationBlock6dof(const VariableTable& vars, const FrameSetup& f,
                      const std::vector<VarRef>& moments, bool rotors)
        : BuiltinBlock("the rotational equations of motion", vars) {
        if (rotors) {
            h_ = in("vehicle.rotor_angular_momentum");
            h_rate_ = in("vehicle.rotor_angular_momentum_rate");
        }
        if (!f.flat() && f.frame == IntegrationFrame::fixed) {
            omega_ = in("frame.angular_velocity");
        }
        q_ = in("state.attitude");
        w_ = in("state.angular_velocity");
        inertia_ = in("vehicle.inertia");
        for (const VarRef& m : moments) {
            moments_.push_back(m.offset);
            add_read(m);
        }
        rate_ = out("motion.attitude_rate");
        accel_ = out("motion.angular_acceleration");
        total_ = out("motion.moment");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 m{};
        for (int o : moments_) {
            m += Vec3::load(v.subspan(o));
        }
        m.store(v.subspan(total_));
        const Vec3 w = Vec3::load(v.subspan(w_));
        const Mat3 inertia = Mat3::load(v.subspan(inertia_));
        // The Euler equations: I dw/dt = M - w x (I w + h) - dh/dt, with h the angular momentum
        // of the rotors' spin relative to the body and dh/dt the rate of its body-frame
        // components.
        Vec3 h{};
        if (h_ >= 0) {
            h = Vec3::load(v.subspan(h_));
            m -= Vec3::load(v.subspan(h_rate_));
        }
        (inverse(inertia) * (m - cross(w, inertia * w + h))).store(v.subspan(accel_));
        // Kinematics of q_int_body, with the rotation relative to the integration frame.
        const Quat q = Quat::load(v.subspan(q_));
        Vec3 w_rel = w;
        if (omega_ >= 0) {
            w_rel -= transpose_times(to_matrix(normalized(q)), Vec3::load(v.subspan(omega_)));
        }
        derivative(q, w_rel).store(v.subspan(rate_));
    }

private:
    int omega_ = -1, h_ = -1, h_rate_ = -1;
    int q_, w_, inertia_, rate_, accel_, total_;
    std::vector<int> moments_;
};

class OrbitBlock final : public BuiltinBlock {
public:
    OrbitBlock(const VariableTable& vars, const FrameSetup& f)
        : BuiltinBlock("the orbit computation", vars), mu_(f.body.mu), radius_(f.body.ellipsoid.a),
          fixed_(f.frame == IntegrationFrame::fixed) {
        pos_ = in("state.position");
        vel_ = in("state.velocity");
        omega_ = in("frame.angular_velocity");
        a_ = out("orbit.semi_major_axis");
        e_ = out("orbit.eccentricity");
        i_ = out("orbit.inclination");
        rp_ = out("orbit.periapsis_altitude");
        ra_ = out("orbit.apoapsis_altitude");
        energy_ = out("orbit.specific_energy");
        speed_ = out("orbit.inertial_speed");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 r = Vec3::load(v.subspan(pos_));
        // The inertial velocity, also when integrating in the rotating frame.
        const Vec3 omega = Vec3::load(v.subspan(omega_));
        const Vec3 vel = fixed_ ? Vec3::load(v.subspan(vel_)) + cross(omega, r) : Vec3::load(v.subspan(vel_));
        const double rn = norm(r);
        const double speed2 = norm2(vel);
        const double energy = 0.5 * speed2 - mu_ / rn;
        const Vec3 h = cross(r, vel);
        const Vec3 e_vec = cross(vel, h) / mu_ - r / rn;
        const double e = norm(e_vec);
        const double a = -mu_ / (2.0 * energy);
        v[a_] = a;
        v[e_] = e;
        const double hn = norm(h);
        // Relative to the equator: the plane perpendicular to the rotation axis.
        const double wn = norm(omega);
        const double cos_i = wn > 0.0 ? dot(h, omega) / (hn * wn) : h.z / hn;
        v[i_] = hn > 0.0 ? std::acos(std::clamp(cos_i, -1.0, 1.0)) : 0.0;
        // From the semi-latus rectum, which stays finite for all conic sections.
        const double p = norm2(h) / mu_;
        v[rp_] = p / (1.0 + e) - radius_;
        v[ra_] = e < 1.0 ? p / (1.0 - e) - radius_ : std::numeric_limits<double>::infinity();
        v[energy_] = energy;
        v[speed_] = std::sqrt(speed2);
    }

private:
    double mu_, radius_;
    bool fixed_;
    int pos_, vel_, omega_, a_, e_, i_, rp_, ra_, energy_, speed_;
};

class LaunchBlock final : public BuiltinBlock {
public:
    explicit LaunchBlock(const VariableTable& vars)
        : BuiltinBlock("the launch distance computation", vars) {
        pos_ = in("geo.position_fixed");
        start_ = in("launch.position_fixed");
        out_ = out("launch.slant_range");
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        v[out_] = norm(Vec3::load(v.subspan(pos_)) - Vec3::load(v.subspan(start_)));
    }

private:
    int pos_, start_, out_;
};

/// The point under the vehicle relative to the launch point, along the central body's
/// ellipsoid (over a flat Earth, in the horizontal plane): launch.ground_range, or with
/// `components` launch.downrange and launch.crossrange. They are separate blocks so that a
/// run that needs only the range, one geodesic, does not compute the components, which take
/// a few.
class GroundRangeBlock final : public BuiltinBlock {
public:
    GroundRangeBlock(const VariableTable& vars, const FrameSetup& f, bool components)
        : BuiltinBlock(components ? "the downrange and crossrange" : "the ground range", vars),
          flat_(f.flat()), components_(components), ellipsoid_(f.body.ellipsoid),
          geodesic_(f.body.ellipsoid) {
        start_ = in("launch.position_fixed");
        if (flat_) {
            pos_ = in("geo.position_fixed");
        } else {
            lat_ = in("geo.latitude");
            lon_ = in("geo.longitude");
        }
        if (components_) {
            azimuth_ = in("launch.azimuth");
            down_ = out("launch.downrange");
            cross_ = out("launch.crossrange");
        } else {
            range_ = out("launch.ground_range");
        }
        if (!flat_) {
            // The launch point's latitude and longitude, kept while it stays the same.
            set_memory_size(6);
        }
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 start = Vec3::load(v.subspan(start_));
        if (flat_) {
            // North and east of the launch point.
            const Vec3 d = Vec3::load(v.subspan(pos_)) - start;
            if (!components_) {
                v[range_] = std::hypot(d.x, d.y);
                return;
            }
            const double c = std::cos(v[azimuth_]);
            const double s = std::sin(v[azimuth_]);
            v[down_] = d.x * c + d.y * s;
            v[cross_] = d.y * c - d.x * s;
            return;
        }
        const Geodetic g = launch_point(ctx, start);
        if (!components_) {
            v[range_] = geodesic_.inverse(g.latitude, g.longitude, v[lat_], v[lon_]).distance;
            return;
        }
        const Geodesic::AlongAcross a =
            geodesic_.along_across(g.latitude, g.longitude, v[azimuth_], v[lat_], v[lon_]);
        v[down_] = a.along;
        v[cross_] = a.across;
    }

private:
    /// The launch point's geodetic coordinates, from the run's memory when the launch point is
    /// the one they were computed for.
    Geodetic launch_point(EvalContext& ctx, const Vec3& start) const {
        const std::span<double> m = memory(ctx);
        if (m.size() == 6 && m[5] == 1.0 && m[0] == start.x && m[1] == start.y &&
            m[2] == start.z) {
            return {m[3], m[4], 0.0};
        }
        const Geodetic g = fixed_to_geodetic(start, ellipsoid_);
        if (m.size() == 6) {
            m[0] = start.x;
            m[1] = start.y;
            m[2] = start.z;
            m[3] = g.latitude;
            m[4] = g.longitude;
            m[5] = 1.0;
        }
        return g;
    }

    bool flat_, components_;
    Ellipsoid ellipsoid_;
    Geodesic geodesic_;
    int start_, pos_ = -1, lat_ = -1, lon_ = -1, azimuth_ = -1, range_ = -1, down_ = -1,
                cross_ = -1;
};

} // namespace

std::unique_ptr<Block> make_orientation_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<OrientationBlock>(vars, frames);
}
std::unique_ptr<Block> make_inertial_matrix_block(const VariableTable& vars) {
    return std::make_unique<InertialMatrixBlock>(vars);
}
std::unique_ptr<Block> make_rotation_angle_block(const VariableTable& vars,
                                                 const FrameSetup& frames) {
    return std::make_unique<RotationAngleBlock>(vars, frames);
}
std::unique_ptr<Block> make_inertial_state_block(const VariableTable& vars,
                                                 const FrameSetup& frames) {
    return std::make_unique<InertialStateBlock>(vars, frames);
}
std::unique_ptr<Block> make_attitude_angles_block(const VariableTable& vars,
                                                  const FrameSetup& frames) {
    return std::make_unique<AttitudeAnglesBlock>(vars, frames);
}
std::unique_ptr<Block> make_fixed_velocity_block(const VariableTable& vars) {
    return std::make_unique<FixedVelocityBlock>(vars);
}
std::unique_ptr<Block> make_date_block(const VariableTable& vars, const FrameSetup& frames,
                                       bool tdb) {
    return std::make_unique<DateBlock>(vars, frames, tdb);
}
std::unique_ptr<Block> make_calendar_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<CalendarBlock>(vars, frames);
}
std::unique_ptr<Block> make_position_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<PositionBlock>(vars, frames);
}
std::unique_ptr<Block> make_terrain_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<TerrainBlock>(vars, frames);
}
std::unique_ptr<Block> make_local_frame_block(const VariableTable& vars) {
    return std::make_unique<LocalFrameBlock>(vars);
}
std::unique_ptr<Block> make_relative_velocity_block(const VariableTable& vars,
                                                    const FrameSetup& frames) {
    return std::make_unique<RelativeVelocityBlock>(vars, frames);
}
std::unique_ptr<Block> make_flight_angles_block(const VariableTable& vars) {
    return std::make_unique<FlightAnglesBlock>(vars);
}
std::unique_ptr<Block> make_air_data_block(const VariableTable& vars, const FrameSetup& frames,
                                           bool wind, const std::vector<VarRef>& gusts) {
    return std::make_unique<AirDataBlock>(vars, frames, wind, gusts);
}
std::unique_ptr<Block> make_air_rates_block(const VariableTable& vars,
                                            const std::vector<VarRef>& gusts) {
    return std::make_unique<AirRatesBlock>(vars, gusts);
}
std::unique_ptr<Block> make_quaternion_attitude_block(const VariableTable& vars) {
    return std::make_unique<QuaternionAttitudeBlock>(vars);
}
std::unique_ptr<Block> make_earth_rate_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<EarthRateBlock>(vars, frames);
}
std::unique_ptr<Block> make_euler_block(const VariableTable& vars) {
    return std::make_unique<EulerBlock>(vars);
}
std::unique_ptr<Block> make_aero_angles_block(const VariableTable& vars) {
    return std::make_unique<AeroAnglesBlock>(vars);
}

std::unique_ptr<Block> make_airspeeds_block(const VariableTable& vars) {
    return std::make_unique<AirspeedsBlock>(vars);
}

std::unique_ptr<Block> make_aero_angular_acceleration_block(const VariableTable& vars,
                                                            const FrameSetup& frames) {
    return std::make_unique<AeroAngularAccelerationBlock>(vars, frames);
}
std::unique_ptr<Block> make_aero_rates_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<AeroRatesBlock>(vars, frames);
}
std::unique_ptr<Block> make_rotation_block_6dof(const VariableTable& vars, const FrameSetup& frames,
                                                const std::vector<VarRef>& moments, bool rotors) {
    return std::make_unique<RotationBlock6dof>(vars, frames, moments, rotors);
}
std::unique_ptr<Block> make_body_axis_block(const VariableTable& vars, AttitudeRule rule) {
    return std::make_unique<BodyAxisBlock>(vars, rule);
}
std::unique_ptr<Block> make_body_frame_block(const VariableTable& vars) {
    return std::make_unique<BodyFrameBlock>(vars);
}
std::unique_ptr<Block> make_eom_block(const VariableTable& vars, const FrameSetup& frames,
                                      const std::vector<VarRef>& forces, bool gravity,
                                      const std::vector<VarRef>& accelerations, MotionKind motion,
                                      const std::string& label) {
    return std::make_unique<EomBlock>(vars, frames, forces, gravity, accelerations, motion, label);
}
std::unique_ptr<Block> make_orbit_block(const VariableTable& vars, const FrameSetup& frames) {
    return std::make_unique<OrbitBlock>(vars, frames);
}
std::unique_ptr<Block> make_launch_block(const VariableTable& vars) {
    return std::make_unique<LaunchBlock>(vars);
}
std::unique_ptr<Block> make_ground_range_block(const VariableTable& vars,
                                               const FrameSetup& frames, bool components) {
    return std::make_unique<GroundRangeBlock>(vars, frames, components);
}

} // namespace flukt::detail
