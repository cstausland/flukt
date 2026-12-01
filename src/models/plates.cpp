// A vehicle's surfaces as flat plates: the push of sunlight, of the light and heat the Earth
// sends back (albedo and infrared, Knocke's model), and of the air in free-molecular flow, with
// their moments.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace flukt {

namespace {

constexpr double pi = std::numbers::pi;
constexpr double light_speed = 299792458.0;  // m/s
constexpr double au = 149597870700.0;        // m

struct Plate {
    double area = 0.0;
    Vec3 normal{1.0, 0.0, 0.0}; ///< Outward, body frame, unit.
    Vec3 position{};            ///< Where the forces act, body frame.
    double specular = 0.0;      ///< Fraction of light reflected like a mirror.
    double diffuse = 0.0;       ///< Fraction reflected diffusely (Lambert); the rest is absorbed.
    double drag = 0.0;          ///< Drag coefficient on the area facing the flow.
};

/// The push of light of pressure p (W/m^2 over c) coming from the direction `towards` (a unit
/// vector from the plate to the source) on a one-sided plate:
///   F = -p A cos(t) [(1 - s) e + (2 s cos(t) + 2 d / 3) n],   cos(t) = n . e > 0.
Vec3 light_force(const Plate& p, double pressure, const Vec3& towards) {
    const double c = dot(p.normal, towards);
    if (!(c > 0.0)) {
        return {};
    }
    return (towards * (1.0 - p.specular) +
            p.normal * (2.0 * p.specular * c + 2.0 * p.diffuse / 3.0)) *
           (-pressure * p.area * c);
}

/// Knocke's albedo and emissivity of the Earth (Knocke, Ries and Tapley, 1988): zonal, with a
/// seasonal term, at the sine of the latitude, `season` days after 22 December 1981.
double knocke(double sin_lat, double season, double base, double seasonal, double polar) {
    const double w = 2.0 * pi / 365.25;
    const double p1 = sin_lat;
    const double p2 = 0.5 * (3.0 * sin_lat * sin_lat - 1.0);
    return base + seasonal * std::cos(w * season) * p1 + polar * p2;
}

class PlatesBlock final : public Block {
public:
    PlatesBlock(const ModelContext& c, std::vector<Plate> plates, std::string sunlight,
                bool earth, double resolution, bool articulated, const Vec3& axis,
                const Vec3& pivot)
        : Block("model '" + c.name() + "'"), plates_(std::move(plates)), earth_(earth),
          resolution_(resolution), articulated_(articulated), axis_(axis), pivot_(pivot) {
        auto read = [&](const std::string& n) {
            const VarRef r = c.var(n);
            add_read(r);
            return r.offset;
        };
        auto write = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        cg_ = read("vehicle.center_of_mass");
        c_int_body_ = read("body.c_int_body");
        if (articulated_) {
            angle_ = read(c.name() + ".angle");
        }
        if (!sunlight.empty()) {
            if (!c.has_var(sunlight + ".direction_body")) {
                throw ConfigError(c.where() + ".sunlight",
                                  "there is no model '" + sunlight +
                                      "' of type \"sunlight\" for the Sun's direction");
            }
            sun_body_ = read(sunlight + ".direction_body");
            sun_flux_ = read(sunlight + ".flux");
            if (earth_) {
                sun_ = read(sunlight + ".direction");
                sun_distance_ = read(sunlight + ".distance");
                solar_flux_ = read(sunlight + ".solar_flux");
                fixed_ = read("geo.position_fixed");
                c_int_fixed_ = read("frame.c_int_fixed");
                time_ = read("time");
                epoch_mjd_ = c.frames().epoch->utc.mjd();
            }
        }
        const bool drag = std::any_of(plates_.begin(), plates_.end(),
                                      [](const Plate& p) { return p.drag > 0.0; });
        if (drag) {
            rho_ = read("atmosphere.density");
            vb_ = read("aero.velocity_body");
        }
        force_ = write("force");
        force_body_ = write("force_body");
        moment_ = write("moment");
        sun_force_ = write("radiation_force_body");
        earth_force_ = write("earth_radiation_force_body");
        drag_force_ = write("drag_force_body");
        earth_flux_ = write("earth_flux");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c_int_body = Mat3::load(v.subspan(c_int_body_));
        const Vec3 cg = Vec3::load(v.subspan(cg_));
        // The plates where they are now, turned with the articulation.
        std::vector<Plate> plates = plates_;
        if (articulated_) {
            const double a = v[angle_];
            const double ca = std::cos(a), sa = std::sin(a);
            auto turn = [&](const Vec3& x) {
                return x * ca + cross(axis_, x) * sa + axis_ * (dot(axis_, x) * (1.0 - ca));
            };
            for (Plate& p : plates) {
                p.normal = turn(p.normal);
                p.position = pivot_ + turn(p.position - pivot_);
            }
        }
        Vec3 f_sun{}, f_earth{}, f_drag{}, m{}, earth_flux{};
        auto add = [&](const Plate& p, const Vec3& f, Vec3& total) {
            total += f;
            m += cross(p.position - cg, f);
        };
        if (sun_body_ >= 0) {
            const Vec3 e = Vec3::load(v.subspan(sun_body_));
            const double pressure = v[sun_flux_] / light_speed;
            if (pressure > 0.0) {
                for (const Plate& p : plates) {
                    add(p, light_force(p, pressure, e), f_sun);
                }
            }
            if (earth_) {
                earth_flux = earth_radiation(v, c_int_body, plates,
                                             [&](const Plate& p, const Vec3& f) { add(p, f, f_earth); });
            }
        }
        if (rho_ >= 0) {
            const Vec3 vb = Vec3::load(v.subspan(vb_));
            const double speed = norm(vb);
            if (speed > 0.0) {
                const Vec3 u = vb / speed; // the direction the plates move through the air
                const double q = 0.5 * v[rho_] * speed * speed;
                for (const Plate& p : plates) {
                    const double c = dot(p.normal, u);
                    if (p.drag > 0.0 && c > 0.0) {
                        add(p, u * (-q * p.drag * p.area * c), f_drag);
                    }
                }
            }
        }
        const Vec3 f = f_sun + f_earth + f_drag;
        f.store(v.subspan(force_body_));
        (c_int_body * f).store(v.subspan(force_));
        m.store(v.subspan(moment_));
        f_sun.store(v.subspan(sun_force_));
        f_earth.store(v.subspan(earth_force_));
        f_drag.store(v.subspan(drag_force_));
        earth_flux.store(v.subspan(earth_flux_));
    }

private:
    /// The light the Earth reflects (albedo) and the heat it radiates (infrared), from the part
    /// of a sphere of the equatorial radius that the vehicle sees, cut into rings about the
    /// point below it and sectors around it. Each element is a Lambertian source: radiance
    /// a S cos(sun) / pi in sunlight, e S / (4 pi) always, with Knocke's albedo a and
    /// emissivity e at its latitude. Each plate takes each element's light on its own, as it
    /// faces it. Returns the sum of the elements' light as a pressure vector along its flow,
    /// integration frame.
    template <class Add>
    Vec3 earth_radiation(std::span<const double> v, const Mat3& c_int_body,
                         const std::vector<Plate>& plates, Add&& add) const {
        constexpr double radius = 6378137.0;
        const Mat3 c_int_fixed = Mat3::load(v.subspan(c_int_fixed_));
        const Vec3 r = Vec3::load(v.subspan(fixed_));
        const double rn = norm(r);
        Vec3 flux{};
        if (rn <= radius) {
            return flux;
        }
        const Vec3 up = r / rn;
        const Vec3 sun = transpose_times(c_int_fixed, Vec3::load(v.subspan(sun_)));
        const double s = v[solar_flux_] * (au / v[sun_distance_]) * (au / v[sun_distance_]);
        const double season = epoch_mjd_ + v[time_] / 86400.0 - 44960.0; // from 1981-12-22
        // Two directions across the vertical.
        Vec3 a = cross(up, Vec3{0.0, 0.0, 1.0});
        if (norm(a) < 1e-9) {
            a = cross(up, Vec3{1.0, 0.0, 0.0});
        }
        a = normalized(a);
        const Vec3 b = cross(up, a);
        const double cap = std::acos(radius / rn);
        const int rings = std::max(1, static_cast<int>(std::ceil(cap / resolution_)));
        const int sectors = std::max(4, static_cast<int>(std::ceil(2.0 * pi / resolution_)));
        const double dpsi = cap / rings, dlam = 2.0 * pi / sectors;
        // From fixed to body components.
        const Mat3 c_body_fixed = transpose(c_int_body) * c_int_fixed;
        for (int i = 0; i < rings; ++i) {
            const double psi = (i + 0.5) * dpsi;
            const double area = radius * radius * std::sin(psi) * dpsi * dlam;
            for (int j = 0; j < sectors; ++j) {
                const double lam = (j + 0.5) * dlam;
                const Vec3 n = up * std::cos(psi) + (a * std::cos(lam) + b * std::sin(lam)) * std::sin(psi);
                const Vec3 d = r - n * radius; // from the element to the vehicle
                const double dn = norm(d);
                const double emission = dot(n, d) / dn;
                if (emission <= 0.0) {
                    continue;
                }
                const double sin_lat = n.z;
                double radiance = knocke(sin_lat, season, 0.68, -0.07, -0.18) * s / (4.0 * pi);
                const double sun_cos = dot(n, sun);
                if (sun_cos > 0.0) {
                    radiance += knocke(sin_lat, season, 0.34, 0.10, 0.29) * s * sun_cos / pi;
                }
                const double irradiance = radiance * emission * area / (dn * dn);
                flux += d * (irradiance / (light_speed * dn));
                const Vec3 towards = c_body_fixed * (d / -dn); // from the vehicle to the element
                for (const Plate& p : plates) {
                    add(p, light_force(p, irradiance / light_speed, towards));
                }
            }
        }
        return c_int_fixed * flux;
    }

    std::vector<Plate> plates_;
    bool earth_;
    double resolution_;
    bool articulated_;
    Vec3 axis_, pivot_;
    double epoch_mjd_ = 0.0;
    int cg_, c_int_body_, angle_ = -1;
    int sun_body_ = -1, sun_flux_ = -1, sun_ = -1, sun_distance_ = -1, solar_flux_ = -1;
    int fixed_ = -1, c_int_fixed_ = -1, time_ = -1, rho_ = -1, vb_ = -1;
    int force_, force_body_, moment_, sun_force_, earth_force_, drag_force_, earth_flux_;
};

Vec3 vec3_option(const json& j, const std::string& where) {
    if (!j.is_array() || j.size() != 3 || !j[0].is_number() || !j[1].is_number() ||
        !j[2].is_number()) {
        throw ConfigError(where, "expected three numbers");
    }
    return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

class Plates final : public ModelType {
public:
    std::string type() const override { return "plates"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "The vehicle's surfaces as flat plates, each with its area, outward normal, "
               "position and optical properties: the push of sunlight (with a \"sunlight\" "
               "model), of the Earth's albedo and infrared (Knocke's model), and drag in "
               "free-molecular flow, with their moments. The plates may turn together about an "
               "axis, as a solar array that follows the Sun.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"angle", Shape::scalar, 0.0, "rad",
                 "How far the plates are turned about \"axis\" (right-handed), with an axis"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"plates", nullptr, true, {},
                 "The plates: a list of {\"area\", \"normal\", \"position\", \"specular\", "
                 "\"diffuse\", \"drag_coefficient\"} (m^2, the outward normal and where the "
                 "forces act in the body frame, the fractions of light reflected like a mirror "
                 "and diffusely, and the drag coefficient on the area facing the flow)"},
                {"sunlight", nullptr, false, {},
                 "The name of a \"sunlight\" model: with it, the push of sunlight"},
                {"earth_radiation", false, false, {},
                 "true adds the Earth's albedo and infrared (needs \"sunlight\")"},
                {"earth_resolution", 0.0873, false, {},
                 "Angular size (rad) of the pieces the visible Earth is cut into for its "
                 "radiation"},
                {"axis", nullptr, false, {},
                 "The axis the plates turn about by \"angle\", body frame"},
                {"pivot", json::array({0.0, 0.0, 0.0}), false, {},
                 "A point on that axis, body frame"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"force", Shape::vec3, "N", "Force on the plates, integration frame"},
                {"force_body", Shape::vec3, "N", "Force on the plates, body frame"},
                {"moment", Shape::vec3, "N m", "Moment about the centre of mass, body frame"},
                {"radiation_force_body", Shape::vec3, "N", "The part of sunlight, body frame"},
                {"earth_radiation_force_body", Shape::vec3, "N",
                 "The part of the Earth's albedo and infrared, body frame"},
                {"drag_force_body", Shape::vec3, "N", "The part of drag, body frame"},
                {"earth_flux", Shape::vec3, "N/m^2",
                 "The Earth's albedo and infrared at the vehicle, added up as a pressure along "
                 "the flow of the light, integration frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& o = c.options();
        const std::string w = c.where();
        const json& list = o.at("plates");
        if (!list.is_array() || list.empty()) {
            throw ConfigError(w + ".plates", "expected a list of plates");
        }
        std::vector<Plate> plates;
        for (std::size_t i = 0; i < list.size(); ++i) {
            const json& p = list[i];
            const std::string pw = w + ".plates[" + std::to_string(i) + "]";
            if (!p.is_object()) {
                throw ConfigError(pw, "expected an object with \"area\" and \"normal\"");
            }
            for (const auto& item : p.items()) {
                static const char* keys[] = {"area", "normal", "position", "specular", "diffuse",
                                             "drag_coefficient"};
                if (std::none_of(std::begin(keys), std::end(keys),
                                 [&](const char* k) { return item.key() == k; })) {
                    throw ConfigError(pw, "unknown key '" + item.key() +
                                              "'; a plate has \"area\", \"normal\", "
                                              "\"position\", \"specular\", \"diffuse\" and "
                                              "\"drag_coefficient\"");
                }
            }
            if (!p.contains("area") || !p.contains("normal")) {
                throw ConfigError(pw, "a plate needs its \"area\" and its \"normal\"");
            }
            auto number = [&](const char* key, double fallback) {
                if (!p.contains(key)) {
                    return fallback;
                }
                if (!p.at(key).is_number()) {
                    throw ConfigError(pw + "." + key, "expected a number");
                }
                return p.at(key).get<double>();
            };
            Plate plate;
            plate.area = number("area", 0.0);
            const Vec3 n = vec3_option(p.at("normal"), pw + ".normal");
            if (norm(n) == 0.0) {
                throw ConfigError(pw + ".normal", "the normal cannot be zero");
            }
            plate.normal = normalized(n);
            if (p.contains("position")) {
                plate.position = vec3_option(p.at("position"), pw + ".position");
            }
            plate.specular = number("specular", 0.0);
            plate.diffuse = number("diffuse", 0.0);
            plate.drag = number("drag_coefficient", 0.0);
            if (!(plate.area >= 0.0) || !(plate.specular >= 0.0) || !(plate.diffuse >= 0.0) ||
                !(plate.specular + plate.diffuse <= 1.0) || !(plate.drag >= 0.0)) {
                throw ConfigError(pw, "the area and the drag coefficient cannot be negative, and "
                                      "the specular and diffuse fractions are each from 0 to 1, "
                                      "together at most 1");
            }
            plates.push_back(plate);
        }
        std::string sunlight;
        if (!o.at("sunlight").is_null()) {
            if (!o.at("sunlight").is_string()) {
                throw ConfigError(w + ".sunlight", "expected the name of a \"sunlight\" model");
            }
            sunlight = o.at("sunlight").get<std::string>();
        }
        if (!o.at("earth_radiation").is_boolean()) {
            throw ConfigError(w + ".earth_radiation", "expected true or false");
        }
        const bool earth = o.at("earth_radiation").get<bool>();
        if (earth && (sunlight.empty() || c.frames().flat() || !c.frames().body.earth())) {
            throw ConfigError(w + ".earth_radiation",
                              "the Earth's radiation needs the Earth as the central body and a "
                              "\"sunlight\" model for the Sun");
        }
        if (!o.at("earth_resolution").is_number() || !(o.at("earth_resolution").get<double>() > 0.0)) {
            throw ConfigError(w + ".earth_resolution", "expected a positive angle in radians");
        }
        const bool articulated = !o.at("axis").is_null();
        Vec3 axis{1.0, 0.0, 0.0};
        if (articulated) {
            axis = vec3_option(o.at("axis"), w + ".axis");
            if (norm(axis) == 0.0) {
                throw ConfigError(w + ".axis", "the axis cannot be zero");
            }
            axis = normalized(axis);
        }
        return std::make_unique<PlatesBlock>(c, std::move(plates), sunlight, earth,
                                             o.at("earth_resolution").get<double>(), articulated,
                                             axis, vec3_option(o.at("pivot"), w + ".pivot"));
    }
};

} // namespace

void register_plate_models(ModelRegistry& registry) {
    registry.add(std::make_shared<Plates>());
}

} // namespace flukt
