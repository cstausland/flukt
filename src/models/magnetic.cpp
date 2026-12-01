// The magnetic field of the central body (the role "magnetic") and the torque on the
// vehicle's magnetic dipole.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/geomag.hpp>
#include <flukt/models/registry.hpp>

#include <cmath>
#include <numbers>
#include <string>

namespace flukt {

namespace {

constexpr double mu0_over_4pi = 1e-7; // T m / A

std::vector<OutputSpec> field_outputs() {
    return {{"field", Shape::vec3, "T", "Magnetic field at the vehicle, integration frame"},
            {"field_ned", Shape::vec3, "T", "Magnetic field, north-east-down"},
            {"field_body", Shape::vec3, "T", "Magnetic field, body frame"},
            {"intensity", Shape::scalar, "T", "Strength of the field"},
            {"declination", Shape::scalar, "rad",
             "Angle of the horizontal field east of true north"},
            {"inclination", Shape::scalar, "rad", "Angle of the field below the horizontal"}};
}

/// The field at the vehicle, from a spherical-harmonic model or a dipole, in the frames the
/// rest of the simulation uses.
class MagneticFieldBlock final : public Block {
public:
    /// A spherical-harmonic model of the Earth.
    MagneticFieldBlock(const ModelContext& c, GeomagModel model)
        : Block("model '" + c.name() + "'"), model_(model), harmonic_(true) {
        if (!c.frames().epoch) {
            throw ConfigError(c.where(), std::string(geomag_name(model)) +
                                             " changes with the years, so it needs a date: give "
                                             "run.epoch");
        }
        year_ = read(c, "time.year");
        day_ = read(c, "time.day_of_year");
        common(c);
    }
    /// A dipole fixed in the central body.
    explicit MagneticFieldBlock(const ModelContext& c) : Block("model '" + c.name() + "'") {
        dipole_ = read(c, c.name() + ".dipole");
        common(c);
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Vec3 r = Vec3::load(v.subspan(fixed_));
        Vec3 b;
        if (harmonic_) {
            const double year = decimal_year(static_cast<int>(v[year_]), v[day_]);
            if ((year < geomag_valid_from(model_) || year > geomag_valid_to(model_)) &&
                ctx.diagnostics != nullptr) {
                ctx.diagnostics->report_outside(this);
            }
            b = geomagnetic_field(model_, year, r);
        } else {
            const double rn = norm(r);
            const Vec3 u = r / rn;
            const Vec3 m = Vec3::load(v.subspan(dipole_));
            b = (u * (3.0 * dot(m, u)) - m) * (mu0_over_4pi / (rn * rn * rn));
        }
        const Vec3 bi = Mat3::load(v.subspan(c_int_fixed_)) * b;
        const Vec3 ned = transpose_times(Mat3::load(v.subspan(c_int_ned_)), bi);
        bi.store(v.subspan(field_));
        ned.store(v.subspan(ned_));
        transpose_times(Mat3::load(v.subspan(c_int_body_)), bi).store(v.subspan(body_));
        v[intensity_] = norm(b);
        v[declination_] = std::atan2(ned.y, ned.x);
        v[inclination_] = std::atan2(ned.z, std::hypot(ned.x, ned.y));
    }

    std::string explain_outside(std::span<const double> v, const VariableTable&) const override {
        const double year = decimal_year(static_cast<int>(v[year_]), v[day_]);
        return std::string(geomag_name(model_)) + " is valid from " +
               std::to_string(geomag_valid_from(model_)).substr(0, 6) + " to " +
               std::to_string(geomag_valid_to(model_)).substr(0, 6) + ", and the date is " +
               std::to_string(year).substr(0, 8);
    }

private:
    int read(const ModelContext& c, const std::string& name) {
        const VarRef r = c.var(name);
        add_read(r);
        return r.offset;
    }
    int write(const ModelContext& c, const char* output) {
        const VarRef r = c.output(output);
        add_write(r);
        return r.offset;
    }
    void common(const ModelContext& c) {
        fixed_ = read(c, "geo.position_fixed");
        c_int_fixed_ = read(c, "frame.c_int_fixed");
        c_int_ned_ = read(c, "frame.c_int_ned");
        c_int_body_ = read(c, "body.c_int_body");
        field_ = write(c, "field");
        ned_ = write(c, "field_ned");
        body_ = write(c, "field_body");
        intensity_ = write(c, "intensity");
        declination_ = write(c, "declination");
        inclination_ = write(c, "inclination");
    }

    GeomagModel model_ = GeomagModel::igrf14;
    bool harmonic_ = false;
    int year_ = -1, day_ = -1, dipole_ = -1;
    int fixed_ = -1, c_int_fixed_ = -1, c_int_ned_ = -1, c_int_body_ = -1;
    int field_ = -1, ned_ = -1, body_ = -1, intensity_ = -1, declination_ = -1, inclination_ = -1;
};

class HarmonicField final : public ModelType {
public:
    explicit HarmonicField(GeomagModel model) : model_(model) {}
    std::string type() const override {
        return model_ == GeomagModel::igrf14 ? "igrf" : "wmm";
    }
    ModelRole role() const override { return ModelRole::magnetic; }
    std::string description() const override {
        return model_ == GeomagModel::igrf14
                   ? "The Earth's main magnetic field from IGRF-14, the International Geomagnetic "
                     "Reference Field of IAGA: spherical harmonics to degree 13, 1900 to 2030."
                   : "The Earth's main magnetic field from the World Magnetic Model 2025 of NOAA "
                     "and NGA: spherical harmonics to degree 12, 2025 to 2030.";
    }
    std::vector<OutputSpec> outputs() const override { return field_outputs(); }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (f.flat() || !f.body.earth()) {
            throw ConfigError(where, std::string(geomag_name(model_)) +
                                         " is the Earth's field; for another body or a flat "
                                         "Earth use \"dipole\"");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<MagneticFieldBlock>(c, model_);
    }

private:
    GeomagModel model_;
};

class DipoleField final : public ModelType {
public:
    std::string type() const override { return "dipole"; }
    ModelRole role() const override { return ModelRole::magnetic; }
    std::string description() const override {
        return "The field of a magnetic dipole at the centre of the central body, fixed in it.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"dipole", Shape::vec3, nullptr, "A m^2",
                 "The dipole moment, in the central body's fixed frame: for the Earth about "
                 "7.7e22 A m^2, pointing to the south of the geographic axis"}};
    }
    std::vector<OutputSpec> outputs() const override { return field_outputs(); }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (f.flat()) {
            throw ConfigError(where, "a dipole at the centre of the body needs a round body, not "
                                     "a flat Earth");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<MagneticFieldBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// The torque on a magnetic dipole

class MagneticDipoleBlock final : public Block {
public:
    explicit MagneticDipoleBlock(const ModelContext& c) : Block("model '" + c.name() + "'") {
        const VarRef m = c.param("dipole");
        const VarRef b = c.var("magnetic.field_body");
        const VarRef out = c.output("moment");
        add_read(m);
        add_read(b);
        add_write(out);
        m_ = m.offset;
        b_ = b.offset;
        out_ = out.offset;
    }
    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        cross(Vec3::load(v.subspan(m_)), Vec3::load(v.subspan(b_))).store(v.subspan(out_));
    }

private:
    int m_, b_, out_;
};

class MagneticDipole final : public ModelType {
public:
    std::string type() const override { return "magnetic_dipole"; }
    ModelRole role() const override { return ModelRole::force; }
    std::string description() const override {
        return "A magnetic dipole in the vehicle, such as magnetorquers (with the dipole a "
               "controller commands) or the residual dipole of its electronics, and the "
               "torque m x B the field (\"magnetic\") exerts on it.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"dipole", Shape::vec3, nullptr, "A m^2", "The dipole moment, body frame"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"moment", Shape::vec3, "N m", "Torque of the field on the dipole, body frame"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<MagneticDipoleBlock>(c);
    }
};

} // namespace

void register_magnetic_models(ModelRegistry& registry) {
    registry.add(std::make_shared<HarmonicField>(GeomagModel::igrf14));
    registry.add(std::make_shared<HarmonicField>(GeomagModel::wmm2025));
    registry.add(std::make_shared<DipoleField>());
    registry.add(std::make_shared<MagneticDipole>());
}

} // namespace flukt
