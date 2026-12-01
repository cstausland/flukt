// Models for orbits: third bodies, gravity-gradient torque, solar radiation pressure and
// spherical-harmonic gravity.

#include <flukt/core/error.hpp>
#include <flukt/frames/ephemeris.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

#include "harmonic_sum.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <sstream>

namespace flukt {

namespace {

std::string join(const std::vector<std::string>& items) {
    std::string out;
    for (const std::string& s : items) {
        out += (out.empty() ? "\"" : ", \"") + s + "\"";
    }
    return out;
}

void require_epoch(const FrameSetup& f, const std::string& where, const std::string& what) {
    if (f.flat()) {
        throw ConfigError(where, what + " needs a round central body");
    }
    if (!f.epoch) {
        throw ConfigError(where, what + " needs the date: set run.epoch");
    }
    if (!f.ephemeris) {
        throw ConfigError(where, what + " needs ephemerides: this build of Flukt has no ERFA, so "
                                        "give a JPL file in run.ephemerides");
    }
}

/// The body named by a model's "body" option, which must not be the central body.
const BodyData& body_option(const ModelContext& c) {
    const std::string name = c.options().at("body").get<std::string>();
    const BodyData* b = find_body(name);
    if (b == nullptr) {
        throw ConfigError(c.where() + ".body", "unknown body \"" + name +
                                                   "\"; available: " + join(body_names()) + "." +
                                                   did_you_mean(name, body_names()));
    }
    if (c.frames().body.data == b) {
        throw ConfigError(c.where() + ".body",
                          "\"" + name + "\" is the central body; its gravity is the gravity model");
    }
    return *b;
}

/// Maps the ICRF axes to the inertial frame of the simulation (they differ only in the simple
/// orientation, whose inertial frame follows the central body's axis).
Mat3 inertial_from_icrf(const FrameSetup& f) {
    return f.orientation ? transpose(f.orientation->icrf_from_inertial()) : Mat3::identity();
}

/// The track of a body relative to the central body, from the run's ephemeris.
EphemerisTrack make_track(const ModelContext& c, const BodyData& body) {
    try {
        return EphemerisTrack(c.frames().ephemeris, body, *c.frames().body.data, *c.frames().epoch,
                              c.options().at("interval").get<double>());
    } catch (const ConfigError&) {
        throw;
    } catch (const Error& e) {
        throw ConfigError(c.where(), e.what());
    }
}

// ---------------------------------------------------------------------------------------------
// Third bodies

/// The pull of a third body on the vehicle, relative to its pull on the central body:
///   a = mu (d - r) / |d - r|^3 - mu d / |d|^3
/// with d the body's and r the vehicle's position relative to the central body.
class ThirdBodyBlock final : public Block {
public:
    ThirdBodyBlock(const ModelContext& c, const BodyData& body)
        : Block("model '" + c.name() + "'"),
          track_(make_track(c, body)),
          to_inertial_(inertial_from_icrf(c.frames())),
          fixed_(c.frames().frame == IntegrationFrame::fixed) {
        if (c.is_set("mu")) {
            mu_slot_ = c.param("mu").offset;
            add_read(c.param("mu"));
        } else {
            mu_ = body.gm_system;
        }
        time_ = c.var("time").offset;
        add_read(c.var("time"));
        position_ = c.var("inertial.position").offset;
        add_read(c.var("inertial.position"));
        if (fixed_) {
            c_ = c.var("frame.c_inertial_fixed").offset;
            add_read(c.var("frame.c_inertial_fixed"));
        }
        out_a_ = c.output("acceleration").offset;
        add_write(c.output("acceleration"));
        out_p_ = c.output("position").offset;
        add_write(c.output("position"));
        set_memory_size(EphemerisTrack::memory_doubles);
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 d = to_inertial_ * track_.position(v[time_], memory(ctx), ctx.error);
        const Vec3 r = Vec3::load(v.subspan(position_));
        const double mu = mu_slot_ >= 0 ? v[mu_slot_] : mu_;
        const Vec3 rel = d - r;
        const double rel3 = std::pow(norm2(rel), 1.5);
        const double d3 = std::pow(norm2(d), 1.5);
        Vec3 a = rel * (mu / rel3) - d * (mu / d3);
        if (fixed_) {
            a = transpose_times(Mat3::load(v.subspan(c_)), a);
        }
        a.store(v.subspan(out_a_));
        d.store(v.subspan(out_p_));
    }

private:
    EphemerisTrack track_;
    Mat3 to_inertial_;
    bool fixed_;
    double mu_ = 0.0;
    int mu_slot_ = -1, time_, position_, c_ = -1, out_a_, out_p_;
};

class ThirdBody final : public ModelType {
public:
    std::string type() const override { return "third_body"; }
    ModelRole role() const override { return ModelRole::perturbation; }
    std::string description() const override {
        return "The gravity of a third body, such as the Sun or the Moon, as a point mass: its "
               "pull on the vehicle less its pull on the central body.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"mu", Shape::scalar, json(), "m^3/s^2",
                 "Gravitational parameter (default: the body's, with its satellites)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"body", json(), true, {}, "The body: \"sun\", \"moon\", a planet or \"earth\""},
                {"interval",
                 3600.0,
                 false,
                 {},
                 "Seconds between the ephemeris points that are interpolated"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Gravitational acceleration from the body, integration frame"},
                {"position", Shape::vec3, "m",
                 "Position of the body relative to the central body, inertial frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_epoch(f, where, "a third body");
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const double interval = c.options().at("interval").is_number()
                                    ? c.options().at("interval").get<double>()
                                    : -1.0;
        if (!(interval > 0.0 && interval <= 86400.0)) {
            throw ConfigError(c.where() + ".interval", "must be more than 0 and at most 86400 s");
        }
        return std::make_unique<ThirdBodyBlock>(c, body_option(c));
    }
};

// ---------------------------------------------------------------------------------------------
// Gravity-gradient torque

/// The torque from the change of gravity across the vehicle, for a point-mass central body:
///   M = 3 mu / r^3 (u x I u), with u the unit vector from the central body, body frame.
class GravityGradientBlock final : public Block {
public:
    explicit GravityGradientBlock(const ModelContext& c) : Block("model '" + c.name() + "'") {
        mu_ = c.param("mu").offset;
        add_read(c.param("mu"));
        r_ = c.var("state.position").offset;
        add_read(c.var("state.position"));
        body_ = c.var("body.c_int_body").offset;
        add_read(c.var("body.c_int_body"));
        inertia_ = c.var("vehicle.inertia").offset;
        add_read(c.var("vehicle.inertia"));
        out_ = c.output("moment").offset;
        add_write(c.output("moment"));
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 r = Vec3::load(v.subspan(r_));
        const double rn = norm(r);
        const Vec3 u = transpose_times(Mat3::load(v.subspan(body_)), r / rn);
        const Vec3 m = cross(u, Mat3::load(v.subspan(inertia_)) * u) * (3.0 * v[mu_] / (rn * rn * rn));
        m.store(v.subspan(out_));
    }

private:
    int mu_, r_, body_, inertia_, out_;
};

class GravityGradient final : public ModelType {
public:
    std::string type() const override { return "gravity_gradient"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "The gravity-gradient torque of a point-mass central body on the vehicle's mass "
               "distribution.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        return {{"mu", Shape::scalar, f.body.mu, "m^3/s^2",
                 "Gravitational parameter of the central body"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"moment", Shape::vec3, "N m", "Gravity-gradient torque, body frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (f.flat()) {
            throw ConfigError(where, "a gravity-gradient torque needs a round central body");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<GravityGradientBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Solar radiation pressure

/// The fraction of the Sun's disk that a spherical body leaves visible, seen from position r
/// with the Sun at d (both relative to the body's centre). Conical: the overlap of the apparent
/// disks (Montenbruck and Gill, Satellite Orbits, section 3.4.2), with a penumbra; cylindrical:
/// lit unless inside the cylinder of the body's shadow.
/// The visible fraction of the Sun's disk, of apparent radius a, behind a body of apparent
/// radius b whose centre is c away from the Sun's (all angles).
double illuminated_fraction(double a, double b, double c) noexcept {
    if (c >= a + b) {
        return 1.0;
    }
    if (c <= b - a) {
        return 0.0; // umbra
    }
    if (c <= a - b) {
        return 1.0 - (b * b) / (a * a); // the body inside the Sun's disk
    }
    const double x = (c * c + a * a - b * b) / (2.0 * c);
    const double y = std::sqrt(std::max(0.0, a * a - x * x));
    const double area = a * a * std::acos(std::clamp(x / a, -1.0, 1.0)) +
                        b * b * std::acos(std::clamp((c - x) / b, -1.0, 1.0)) - c * y;
    return 1.0 - area / (std::numbers::pi * a * a);
}

struct Shadow {
    double fraction = 1.0; ///< Of the Sun's disk that is visible.
    /// Zero at the edges of the penumbra and of the umbra (rad; m for the cylindrical shadow),
    /// where the force has kinks; positive outside them.
    double outer_edge = 1.0, inner_edge = 1.0;
};

Shadow illumination(const Vec3& r, const Vec3& d, double body_radius, double sun_radius,
                    bool conical) noexcept {
    const Vec3 to_sun = d - r;
    Shadow s;
    if (!conical) {
        const Vec3 u = d / norm(d);
        const double along = dot(r, u);
        const double off_axis = norm(r - u * along) - body_radius;
        s.outer_edge = s.inner_edge = along < 0.0 ? off_axis : body_radius;
        s.fraction = along < 0.0 && off_axis < 0.0 ? 0.0 : 1.0;
        return s;
    }
    const double rn = norm(r), sn = norm(to_sun);
    const double a = std::asin(std::min(1.0, sun_radius / sn));  // apparent radius of the Sun
    const double b = std::asin(std::min(1.0, body_radius / rn)); // of the central body
    const double c = std::acos(std::clamp(-dot(r, to_sun) / (rn * sn), -1.0, 1.0)); // apart
    s.outer_edge = c - (a + b);
    s.inner_edge = c - std::abs(b - a);
    s.fraction = illuminated_fraction(a, b, c);
    return s;
}

/// The push of sunlight on a vehicle of constant cross-section (a cannonball):
///   F = Cr A P (AU / s)^2 nu u
/// with s the distance from the Sun, u the unit vector away from it and nu the fraction of the
/// Sun that is visible.
class RadiationPressureBlock final : public Block {
public:
    RadiationPressureBlock(const ModelContext& c, int shadow)
        : Block("model '" + c.name() + "'"),
          track_(make_track(c, *find_body("sun"))),
          to_inertial_(inertial_from_icrf(c.frames())),
          fixed_(c.frames().frame == IntegrationFrame::fixed), shadow_(shadow),
          body_radius_(c.frames().body.ellipsoid.a), sun_radius_(find_body("sun")->radii[0]),
          stretch_(1.0 / (1.0 - c.frames().body.ellipsoid.f) - 1.0) {
        area_ = c.param("area").offset;
        add_read(c.param("area"));
        cr_ = c.param("cr").offset;
        add_read(c.param("cr"));
        pressure_ = c.param("pressure").offset;
        add_read(c.param("pressure"));
        time_ = c.var("time").offset;
        add_read(c.var("time"));
        position_ = c.var("inertial.position").offset;
        add_read(c.var("inertial.position"));
        // The body-fixed frame: for rotating the force into it, and for the direction of the
        // body's axis, along which its shadow is flattened.
        if (fixed_ || (shadow_ != 0 && stretch_ != 0.0)) {
            c_ = c.var("frame.c_inertial_fixed").offset;
            add_read(c.var("frame.c_inertial_fixed"));
        }
        out_f_ = c.output("force").offset;
        add_write(c.output("force"));
        out_nu_ = c.output("illumination").offset;
        add_write(c.output("illumination"));
        out_outer_ = c.output("shadow_edge").offset;
        add_write(c.output("shadow_edge"));
        out_inner_ = c.output("umbra_edge").offset;
        add_write(c.output("umbra_edge"));
        if (shadow_ != 0) {
            // The force has kinks at both edges; the integrator stops there.
            add_kink(c.output("shadow_edge"));
            add_kink(c.output("umbra_edge"));
        }
        set_memory_size(EphemerisTrack::memory_doubles);
    }

    void evaluate(EvalContext& ctx) const override {
        constexpr double au = 149597870700.0;
        const std::span<double> v = ctx.values;
        const Vec3 d = to_inertial_ * track_.position(v[time_], memory(ctx), ctx.error);
        const Vec3 r = Vec3::load(v.subspan(position_));
        const Vec3 away = r - d; // from the Sun to the vehicle
        const double s2 = norm2(away);
        Shadow sh;
        if (shadow_ != 0) {
            if (stretch_ != 0.0) {
                // The shadow of the ellipsoid: stretched along the body's axis by a / b, the
                // ellipsoid becomes a sphere of the equatorial radius, and a line of sight that
                // misses one misses the other.
                const Vec3 k = Mat3::load(v.subspan(c_)).column(2);
                const Vec3 rs = r + k * (stretch_ * dot(r, k));
                const Vec3 ds = d + k * (stretch_ * dot(d, k));
                sh = illumination(rs, ds, body_radius_, sun_radius_, shadow_ == 2);
            } else {
                sh = illumination(r, d, body_radius_, sun_radius_, shadow_ == 2);
            }
        }
        const double nu = sh.fraction;
        Vec3 f = away * (v[cr_] * v[area_] * v[pressure_] * (au * au / s2) * nu / std::sqrt(s2));
        if (fixed_) {
            f = transpose_times(Mat3::load(v.subspan(c_)), f);
        }
        f.store(v.subspan(out_f_));
        v[out_nu_] = nu;
        v[out_outer_] = sh.outer_edge;
        v[out_inner_] = sh.inner_edge;
    }

private:
    EphemerisTrack track_;
    Mat3 to_inertial_;
    bool fixed_;
    int shadow_; // 0 none, 1 cylindrical, 2 conical
    double body_radius_, sun_radius_;
    double stretch_; ///< a / b - 1 of the central body's ellipsoid.
    int area_, cr_, pressure_, time_, position_, c_ = -1, out_f_, out_nu_, out_outer_, out_inner_;
};

class RadiationPressure final : public ModelType {
public:
    std::string type() const override { return "radiation_pressure"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "Solar radiation pressure on a vehicle of constant cross-section, with the "
               "shadow of the central body.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"area", Shape::scalar, json(), "m^2", "Cross-section facing the Sun"},
                {"cr", Shape::scalar, 1.0, "",
                 "Reflectivity coefficient: 1 absorbs all light, 2 reflects it all back"},
                {"pressure", Shape::scalar, 4.56e-6, "N/m^2",
                 "Radiation pressure of sunlight at 1 au (absorbed)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"shadow",
                 "conical",
                 false,
                 {"conical", "cylindrical", "none"},
                 "Shadow of the central body: with a penumbra, a sharp cylinder, or none"},
                {"interval",
                 3600.0,
                 false,
                 {},
                 "Seconds between the points of the Sun's ephemeris that are interpolated"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Radiation force, integration frame"},
                {"illumination", Shape::scalar, "",
                 "Fraction of the Sun's disk visible from the vehicle"},
                {"shadow_edge", Shape::scalar, "rad",
                 "Angle to the edge of the penumbra, positive outside it (for the cylindrical "
                 "shadow: distance, m); the integrator stops where it changes sign"},
                {"umbra_edge", Shape::scalar, "rad",
                 "Angle to the edge of the umbra, positive outside it (m for the cylindrical "
                 "shadow)"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_epoch(f, where, "radiation pressure");
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        // Around the Sun itself the Sun sits at the origin and casts no shadow.
        const std::string shadow =
            c.frames().body.name == "sun" ? "none" : c.options().at("shadow").get<std::string>();
        return std::make_unique<RadiationPressureBlock>(c, shadow == "none"          ? 0
                                                           : shadow == "cylindrical" ? 1
                                                                                     : 2);
    }
};

// ---------------------------------------------------------------------------------------------
// Sunlight at the vehicle

/// Where the Sun is seen from the vehicle, and how much of it: for models and sensors that need
/// the Sun's direction (flat plates, sun sensors) rather than a force of their own.
class SunlightBlock final : public Block {
public:
    SunlightBlock(const ModelContext& c, int shadow)
        : Block("model '" + c.name() + "'"), track_(make_track(c, *find_body("sun"))),
          to_inertial_(inertial_from_icrf(c.frames())),
          fixed_(c.frames().frame == IntegrationFrame::fixed), shadow_(shadow),
          body_radius_(c.frames().body.ellipsoid.a), sun_radius_(find_body("sun")->radii[0]),
          stretch_(1.0 / (1.0 - c.frames().body.ellipsoid.f) - 1.0) {
        auto read = [&](const VarRef& r) {
            add_read(r);
            return r.offset;
        };
        auto write = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        flux_ = read(c.param("solar_flux"));
        time_ = read(c.var("time"));
        position_ = read(c.var("inertial.position"));
        c_int_body_ = read(c.var("body.c_int_body"));
        if (fixed_ || (shadow_ != 0 && stretch_ != 0.0)) {
            c_ = read(c.var("frame.c_inertial_fixed"));
        }
        direction_ = write("direction");
        direction_body_ = write("direction_body");
        distance_ = write("distance");
        nu_ = write("illumination");
        out_flux_ = write("flux");
        outer_ = write("shadow_edge");
        inner_ = write("umbra_edge");
        if (shadow_ != 0) {
            add_kink(c.output("shadow_edge"));
            add_kink(c.output("umbra_edge"));
        }
        set_memory_size(EphemerisTrack::memory_doubles);
    }

    void evaluate(EvalContext& ctx) const override {
        constexpr double au = 149597870700.0;
        const std::span<double> v = ctx.values;
        const Vec3 d = to_inertial_ * track_.position(v[time_], memory(ctx), ctx.error);
        const Vec3 r = Vec3::load(v.subspan(position_));
        const Vec3 to_sun = d - r;
        const double s = norm(to_sun);
        Shadow sh;
        if (shadow_ != 0) {
            if (stretch_ != 0.0) {
                const Vec3 k = Mat3::load(v.subspan(c_)).column(2);
                sh = illumination(r + k * (stretch_ * dot(r, k)), d + k * (stretch_ * dot(d, k)),
                                  body_radius_, sun_radius_, shadow_ == 2);
            } else {
                sh = illumination(r, d, body_radius_, sun_radius_, shadow_ == 2);
            }
        }
        Vec3 u = to_sun / s;
        if (fixed_) {
            u = transpose_times(Mat3::load(v.subspan(c_)), u);
        }
        u.store(v.subspan(direction_));
        transpose_times(Mat3::load(v.subspan(c_int_body_)), u).store(v.subspan(direction_body_));
        v[distance_] = s;
        v[nu_] = sh.fraction;
        v[out_flux_] = v[flux_] * (au / s) * (au / s) * sh.fraction;
        v[outer_] = sh.outer_edge;
        v[inner_] = sh.inner_edge;
    }

private:
    EphemerisTrack track_;
    Mat3 to_inertial_;
    bool fixed_;
    int shadow_;
    double body_radius_, sun_radius_, stretch_;
    int flux_, time_, position_, c_int_body_, c_ = -1;
    int direction_, direction_body_, distance_, nu_, out_flux_, outer_, inner_;
};

class Sunlight final : public ModelType {
public:
    std::string type() const override { return "sunlight"; }
    ModelRole role() const override { return ModelRole::other; }
    std::string description() const override {
        return "Where the Sun is seen from the vehicle and how much of its disk the central body "
               "leaves visible, and the flux of its light: for flat plates and sun sensors.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"solar_flux", Shape::scalar, 1361.0, "W/m^2",
                 "The Sun's flux at 1 au (the total solar irradiance)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"shadow",
                 "conical",
                 false,
                 {"conical", "cylindrical", "none"},
                 "Shadow of the central body: with a penumbra, a sharp cylinder, or none"},
                {"interval",
                 3600.0,
                 false,
                 {},
                 "Seconds between the points of the Sun's ephemeris that are interpolated"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"direction", Shape::vec3, "",
                 "Unit vector from the vehicle to the Sun, integration frame"},
                {"direction_body", Shape::vec3, "", "The same, body frame"},
                {"distance", Shape::scalar, "m", "Distance to the Sun"},
                {"illumination", Shape::scalar, "",
                 "Fraction of the Sun's disk visible from the vehicle"},
                {"flux", Shape::scalar, "W/m^2",
                 "The Sun's flux at the vehicle, with the shadow"},
                {"shadow_edge", Shape::scalar, "rad",
                 "Angle to the edge of the penumbra, positive outside it; the integrator stops "
                 "where it changes sign"},
                {"umbra_edge", Shape::scalar, "rad",
                 "Angle to the edge of the umbra, positive outside it"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_epoch(f, where, "sunlight");
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const std::string shadow =
            c.frames().body.name == "sun" ? "none" : c.options().at("shadow").get<std::string>();
        return std::make_unique<SunlightBlock>(c, shadow == "none"          ? 0
                                                  : shadow == "cylindrical" ? 1
                                                                            : 2);
    }
};

// ---------------------------------------------------------------------------------------------
// Spherical harmonics

/// A gravity field: fully normalized coefficients up to some degree, with the gravitational
/// parameter and reference radius they belong to (zero when not given).
struct GravityField {
    int degree = 0;
    std::vector<double> c, s; ///< Triangular: index n (n + 1) / 2 + m.
    double mu = 0.0, radius = 0.0;
    std::string name;
};

int tri(int n, int m) {
    return n * (n + 1) / 2 + m;
}

double parse_number(std::string text) {
    std::replace(text.begin(), text.end(), 'D', 'E');
    std::replace(text.begin(), text.end(), 'd', 'e');
    return std::stod(text);
}

/// Reads a gravity field in the ICGEM format (https://icgem.gfz-potsdam.de): a header up to
/// "end_of_head", then lines "gfc n m C S [sigmas]".
GravityField read_icgem(const std::string& text, const std::string& where) {
    GravityField g;
    std::istringstream in(text);
    std::string line;
    bool body = false;
    bool normalized = true;
    struct Row {
        int n, m;
        double c, s;
    };
    std::vector<Row> rows;
    int line_number = 0;
    while (std::getline(in, line)) {
        ++line_number;
        std::istringstream ls(line);
        std::string key;
        if (!(ls >> key)) {
            continue;
        }
        if (!body) {
            std::string value;
            ls >> value;
            if (key == "end_of_head") {
                body = true;
            } else if (key == "earth_gravity_constant" || key == "gravity_constant") {
                g.mu = parse_number(value);
            } else if (key == "radius") {
                g.radius = parse_number(value);
            } else if (key == "modelname") {
                g.name = value;
            } else if (key == "norm") {
                normalized = value != "unnormalized";
            }
            continue;
        }
        if (key != "gfc") {
            throw ConfigError(where, "line " + std::to_string(line_number) + ": \"" + key +
                                         "\" terms (time-variable fields) are not supported; "
                                         "only \"gfc\" lines");
        }
        Row r{};
        std::string c, s;
        if (!(ls >> r.n >> r.m >> c >> s) || r.n < 0 || r.m < 0 || r.m > r.n) {
            throw ConfigError(where,
                              "line " + std::to_string(line_number) + ": expected \"gfc n m C S\"");
        }
        r.c = parse_number(c);
        r.s = parse_number(s);
        rows.push_back(r);
    }
    if (!body) {
        throw ConfigError(where, "not an ICGEM gravity field: no \"end_of_head\" line");
    }
    for (const Row& r : rows) {
        g.degree = std::max(g.degree, r.n);
    }
    g.c.assign(static_cast<std::size_t>(tri(g.degree + 1, 0)), 0.0);
    g.s.assign(g.c.size(), 0.0);
    for (const Row& r : rows) {
        double scale = 1.0;
        if (!normalized) {
            // Unnormalized coefficients times sqrt((n + m)! / ((2 - d0m) (2n + 1) (n - m)!)).
            double f = 1.0;
            for (int k = r.n - r.m + 1; k <= r.n + r.m; ++k) {
                f *= k;
            }
            scale = std::sqrt(f / ((r.m == 0 ? 1.0 : 2.0) * (2.0 * r.n + 1.0)));
        }
        g.c[static_cast<std::size_t>(tri(r.n, r.m))] = r.c * scale;
        g.s[static_cast<std::size_t>(tri(r.n, r.m))] = r.s * scale;
    }
    return g;
}

/// Inline coefficients: [[n, m, C, S], ...], fully normalized.
GravityField read_inline(const json& list, const std::string& where) {
    GravityField g;
    if (!list.is_array()) {
        throw ConfigError(where, "expected a file name, or a list of [n, m, C, S]");
    }
    for (std::size_t i = 0; i < list.size(); ++i) {
        const json& row = list[i];
        if (!row.is_array() || row.size() != 4 || !row[0].is_number_integer() ||
            !row[1].is_number_integer() || !row[2].is_number() || !row[3].is_number() ||
            row[0].get<int>() < 0 || row[1].get<int>() < 0 ||
            row[1].get<int>() > row[0].get<int>()) {
            throw ConfigError(index_path(where, i), "expected [n, m, C, S] with 0 <= m <= n");
        }
        g.degree = std::max(g.degree, row[0].get<int>());
    }
    g.c.assign(static_cast<std::size_t>(tri(g.degree + 1, 0)), 0.0);
    g.s.assign(g.c.size(), 0.0);
    for (const json& row : list) {
        const auto k = static_cast<std::size_t>(tri(row[0].get<int>(), row[1].get<int>()));
        g.c[k] = row[2].get<double>();
        g.s[k] = row[3].get<double>();
    }
    return g;
}

/// Gravity from spherical harmonics, with the fully normalized Cunningham recursion (Montenbruck
/// and Gill, Satellite Orbits, section 3.2, normalized). It works in the body-fixed frame, in
/// Cartesian coordinates, so it has no singularity at the poles.
class HarmonicsBlock final : public Block {
public:
    HarmonicsBlock(const ModelContext& c, const GravityField& field, int degree, int order,
                   double mu, double radius)
        : Block("model '" + c.name() + "'"), sum_(degree, order), mu_(mu), radius_(radius) {
        if (c.is_set("mu")) {
            mu_slot_ = c.param("mu").offset;
            add_read(c.param("mu"));
        }
        pos_ = c.var("state.position").offset;
        add_read(c.var("state.position"));
        rotating_ = c.frames().frame == IntegrationFrame::inertial;
        if (rotating_) {
            c_ = c.var("frame.c_int_fixed").offset;
            add_read(c.var("frame.c_int_fixed"));
        }
        out_ = c.output("acceleration").offset;
        add_write(c.output("acceleration"));
        // Coefficients up to the degree and order used.
        c_nm_.assign(sum_.size(), 0.0);
        s_nm_.assign(sum_.size(), 0.0);
        for (int n = 0; n <= degree; ++n) {
            for (int m = 0; m <= std::min(n, order); ++m) {
                if (n <= field.degree) {
                    c_nm_[detail::harmonic_index(n, m)] =
                        field.c[static_cast<std::size_t>(tri(n, m))];
                    s_nm_[detail::harmonic_index(n, m)] =
                        field.s[static_cast<std::size_t>(tri(n, m))];
                }
            }
        }
        // The central term; a field file may leave it out.
        c_nm_[0] = 1.0;
        set_memory_size(static_cast<int>(sum_.scratch_size()));
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        Vec3 r = Vec3::load(v.subspan(pos_));
        Mat3 c = Mat3::identity();
        if (rotating_) {
            c = Mat3::load(v.subspan(c_));
            r = transpose_times(c, r);
        }
        const double mu = mu_slot_ >= 0 ? v[mu_slot_] : mu_;
        Vec3 a = sum_.acceleration(c_nm_.data(), s_nm_.data(), r, mu, radius_, memory(ctx).data());
        if (rotating_) {
            a = c * a;
        }
        a.store(v.subspan(out_));
    }

private:
    detail::HarmonicSum sum_;
    double mu_, radius_;
    int mu_slot_ = -1, pos_, c_ = -1, out_;
    bool rotating_;
    std::vector<double> c_nm_, s_nm_;
};

class Harmonics final : public ModelType {
public:
    std::string type() const override { return "harmonics"; }
    ModelRole role() const override { return ModelRole::gravity; }
    std::string description() const override {
        return "Gravity from a spherical-harmonic field, such as EGM2008, read from an ICGEM "
               "file or given as a list of coefficients.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"mu", Shape::scalar, json(), "m^3/s^2",
                 "Gravitational parameter (default: the field file's, else the central body's)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"coefficients",
                 json(),
                 true,
                 {},
                 "An ICGEM file (.gfc), or a list of [n, m, C, S], fully normalized"},
                {"degree", json(), false, {}, "Highest degree used (default: all)"},
                {"order", json(), false, {}, "Highest order used (default: the degree)"},
                {"radius",
                 json(),
                 false,
                 {},
                 "Reference radius of the coefficients, m (default: the file's, else the "
                 "central body's equatorial radius)"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Gravitational acceleration, integration frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (f.flat()) {
            throw ConfigError(where, "spherical harmonics need a round central body");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& source = c.options().at("coefficients");
        const std::string w = c.where() + ".coefficients";
        GravityField field = source.is_string()
                                 ? read_icgem(c.read_file(source.get<std::string>()), w)
                                 : read_inline(source, w);
        auto integer = [&](const char* key, int fallback) {
            const json& o = c.options().at(key);
            if (o.is_null()) {
                return fallback;
            }
            if (!o.is_number_integer() || o.get<int>() < 0) {
                throw ConfigError(c.where() + "." + key, "expected a whole number of at least 0");
            }
            return o.get<int>();
        };
        const int degree = integer("degree", field.degree);
        const int order = integer("order", degree);
        if (order > degree) {
            throw ConfigError(c.where() + ".order", "cannot exceed the degree");
        }
        if (degree > field.degree) {
            throw ConfigError(c.where() + ".degree", "the field has coefficients up to degree " +
                                                         std::to_string(field.degree));
        }
        double radius = field.radius > 0.0 ? field.radius : c.frames().body.ellipsoid.a;
        if (!c.options().at("radius").is_null()) {
            radius = c.options().at("radius").get<double>();
        }
        const double mu = field.mu > 0.0 ? field.mu : c.frames().body.mu;
        return std::make_unique<HarmonicsBlock>(c, field, degree, order, mu, radius);
    }
};

} // namespace

void register_orbital_models(ModelRegistry& r) {
    r.add(std::make_shared<ThirdBody>());
    r.add(std::make_shared<GravityGradient>());
    r.add(std::make_shared<Harmonics>());
    r.add(std::make_shared<RadiationPressure>());
    r.add(std::make_shared<Sunlight>());
}

} // namespace flukt
