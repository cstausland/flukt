#include "mass.hpp"

#include <algorithm>
#include <numbers>
#include <utility>

namespace flukt::detail {

namespace {

constexpr double pi = std::numbers::pi;

Mat3 outer(const Vec3& a, const Vec3& b) {
    return Mat3::from_rows(a.x * b, a.y * b, a.z * b);
}

/// The inertia of a point mass of 1 at d about the origin: |d|^2 1 - d d^T.
Mat3 offset_inertia(const Vec3& d) {
    return Mat3::identity() * dot(d, d) + outer(d, d) * -1.0;
}

/// The rate of offset_inertia(d) when d changes at dd.
Mat3 offset_inertia_rate(const Vec3& d, const Vec3& dd) {
    return Mat3::identity() * (2.0 * dot(d, dd)) + (outer(dd, d) + outer(d, dd)) * -1.0;
}

/// An axisymmetric inertia: `axial` about the unit axis a, `transverse` about any axis
/// perpendicular to it.
Mat3 axisymmetric(const Vec3& a, double axial, double transverse) {
    const Mat3 along = outer(a, a);
    return along * axial + (Mat3::identity() + along * -1.0) * transverse;
}

int slot(const VariableTable& vars, std::string_view name) {
    return vars.resolve(name, "").offset;
}

} // namespace

PartProperties shaped_part(const PartSpec& p, double m, double m_rate) noexcept {
    PartProperties out;
    out.center_of_mass = p.position;
    double axial = 0.0, transverse = 0.0, axial_rate = 0.0, transverse_rate = 0.0;
    switch (p.shape) {
    case PartSpec::Shape::cylinder: {
        const double r2 = p.radius * p.radius;
        const double ka = r2 / 2.0;
        const double kt = (3.0 * r2 + p.length * p.length) / 12.0;
        axial = m * ka;
        transverse = m * kt;
        axial_rate = m_rate * ka;
        transverse_rate = m_rate * kt;
        break;
    }
    case PartSpec::Shape::hollow_cylinder: {
        // The bore's radius squared, q, follows from the mass left: m = density pi (R^2 - q) L.
        const double r2 = p.radius * p.radius;
        const double per_q = p.density * pi * p.length;
        double q = r2 - m / per_q;
        double q_rate = -m_rate / per_q;
        if (q < 0.0) { // more mass than the full cylinder holds
            q = 0.0;
            q_rate = 0.0;
        } else if (q > r2) {
            q = r2;
            q_rate = 0.0;
        }
        const double l2 = p.length * p.length / 12.0;
        axial = m * (r2 + q) / 2.0;
        transverse = m * ((r2 + q) / 4.0 + l2);
        axial_rate = m_rate * (r2 + q) / 2.0 + m * q_rate / 2.0;
        transverse_rate = m_rate * ((r2 + q) / 4.0 + l2) + m * q_rate / 4.0;
        break;
    }
    case PartSpec::Shape::tank: {
        // The liquid fills the tank from the end at `position`, to the height h.
        const double r2 = p.radius * p.radius;
        const double per_h = p.density * pi * r2;
        const double h = m / per_h;
        const double h_rate = m_rate / per_h;
        out.center_of_mass = p.position + (h / 2.0) * p.axis;
        out.center_of_mass_rate = (h_rate / 2.0) * p.axis;
        axial = m * r2 / 2.0;
        transverse = m * (3.0 * r2 + h * h) / 12.0;
        axial_rate = m_rate * r2 / 2.0;
        transverse_rate = m_rate * (3.0 * r2 + h * h) / 12.0 + m * h * h_rate / 6.0;
        break;
    }
    case PartSpec::Shape::general:
        break;
    }
    out.inertia = axisymmetric(p.axis, axial, transverse);
    out.inertia_rate = axisymmetric(p.axis, axial_rate, transverse_rate);
    return out;
}

// ---------------------------------------------------------------------------------------------

PartsBlock::PartsBlock(const VariableTable& vars, std::vector<PartSpec> parts)
    : Block("the vehicle's parts"), parts_(std::move(parts)) {
    for (const PartSpec& p : parts_) {
        const std::string base = "vehicle." + p.name;
        add_read(vars.resolve(base + ".mass", ""));
        if (p.shape == PartSpec::Shape::general) {
            add_read(vars.resolve(base + ".center_of_mass", ""));
            add_read(vars.resolve(base + ".inertia", ""));
        } else {
            add_write(vars.resolve(base + ".center_of_mass", ""));
            add_write(vars.resolve(base + ".inertia", ""));
        }
    }
    add_write(vars.resolve("vehicle.mass", ""));
    add_write(vars.resolve("vehicle.center_of_mass", ""));
    add_write(vars.resolve("vehicle.inertia", ""));
    mass_ = slot(vars, "vehicle.mass");
    cm_ = slot(vars, "vehicle.center_of_mass");
    inertia_ = slot(vars, "vehicle.inertia");
}

void PartsBlock::evaluate(EvalContext& ctx) const {
    const std::span<double> v = ctx.values;
    double m = 0.0;
    Vec3 moment{};
    for (const PartSpec& p : parts_) {
        const double mk = v[p.mass];
        if (p.shape != PartSpec::Shape::general) {
            const PartProperties props = shaped_part(p, mk, 0.0);
            props.center_of_mass.store(v.subspan(p.center_of_mass));
            props.inertia.store(v.subspan(p.inertia));
        }
        m += mk;
        moment += mk * Vec3::load(v.subspan(p.center_of_mass));
    }
    const Vec3 c = m != 0.0 ? moment / m : Vec3{};
    Mat3 inertia{};
    for (const PartSpec& p : parts_) {
        const double mk = v[p.mass];
        inertia = inertia + Mat3::load(v.subspan(p.inertia)) +
                  offset_inertia(Vec3::load(v.subspan(p.center_of_mass)) - c) * mk;
    }
    v[mass_] = m;
    c.store(v.subspan(cm_));
    inertia.store(v.subspan(inertia_));
}

PartsRatesBlock::PartsRatesBlock(const VariableTable& vars, std::vector<PartSpec> parts)
    : Block("the rates of the vehicle's parts"), parts_(std::move(parts)) {
    for (const PartSpec& p : parts_) {
        const std::string base = "vehicle." + p.name;
        add_read(vars.resolve(base + ".mass", ""));
        add_read(vars.resolve(base + ".mass_rate", ""));
        add_read(vars.resolve(base + ".center_of_mass", ""));
        add_read(vars.resolve(base + ".inertia", ""));
        if (p.shape == PartSpec::Shape::general) {
            add_read(vars.resolve(base + ".center_of_mass_rate", ""));
            add_read(vars.resolve(base + ".inertia_rate", ""));
        }
    }
    add_read(vars.resolve("vehicle.mass", ""));
    add_read(vars.resolve("vehicle.center_of_mass", ""));
    add_write(vars.resolve("vehicle.center_of_mass_rate", ""));
    add_write(vars.resolve("vehicle.inertia_rate", ""));
    cm_rate_ = slot(vars, "vehicle.center_of_mass_rate");
    inertia_rate_ = slot(vars, "vehicle.inertia_rate");
}

void PartsRatesBlock::evaluate(EvalContext& ctx) const {
    const std::span<double> v = ctx.values;
    double m = 0.0, m_rate = 0.0;
    Vec3 moment{}, moment_rate{};
    for (const PartSpec& p : parts_) {
        const double mk = v[p.mass];
        const double rk = v[p.mass_rate];
        const Vec3 ck = Vec3::load(v.subspan(p.center_of_mass));
        Vec3 ck_rate{};
        if (p.shape == PartSpec::Shape::general) {
            ck_rate = Vec3::load(v.subspan(p.center_of_mass_rate));
        } else {
            ck_rate = shaped_part(p, mk, rk).center_of_mass_rate;
        }
        m += mk;
        m_rate += rk;
        moment += mk * ck;
        moment_rate += rk * ck + mk * ck_rate;
    }
    if (m == 0.0) {
        Vec3{}.store(v.subspan(cm_rate_));
        Mat3{}.store(v.subspan(inertia_rate_));
        return;
    }
    const Vec3 c = moment / m;
    const Vec3 c_rate = (moment_rate - m_rate * c) / m;
    Mat3 inertia_rate{};
    for (const PartSpec& p : parts_) {
        const double mk = v[p.mass];
        const double rk = v[p.mass_rate];
        const Vec3 d = Vec3::load(v.subspan(p.center_of_mass)) - c;
        Vec3 ck_rate{};
        Mat3 ik_rate{};
        if (p.shape == PartSpec::Shape::general) {
            ck_rate = Vec3::load(v.subspan(p.center_of_mass_rate));
            ik_rate = Mat3::load(v.subspan(p.inertia_rate));
        } else {
            const PartProperties props = shaped_part(p, mk, rk);
            ck_rate = props.center_of_mass_rate;
            ik_rate = props.inertia_rate;
        }
        inertia_rate = inertia_rate + ik_rate + offset_inertia(d) * rk +
                       offset_inertia_rate(d, ck_rate - c_rate) * mk;
    }
    c_rate.store(v.subspan(cm_rate_));
    inertia_rate.store(v.subspan(inertia_rate_));
}

// ---------------------------------------------------------------------------------------------

RotorsBlock::RotorsBlock(const VariableTable& vars, const std::vector<std::string>& rotors)
    : Block("the angular momentum of the rotors") {
    auto read = [&](const std::string& name) {
        const VarRef r = vars.resolve(name, "");
        add_read(r);
        return r.offset;
    };
    for (const std::string& name : rotors) {
        const std::string base = "vehicle." + name;
        rotors_.push_back({read(base + ".axis"), read(base + ".axis_rate"), read(base + ".inertia"),
                           read(base + ".inertia_rate"), read(base + ".speed"),
                           read(base + ".speed_rate")});
    }
    add_write(vars.resolve("vehicle.rotor_angular_momentum", ""));
    add_write(vars.resolve("vehicle.rotor_angular_momentum_rate", ""));
    h_ = slot(vars, "vehicle.rotor_angular_momentum");
    h_rate_ = slot(vars, "vehicle.rotor_angular_momentum_rate");
}

void RotorsBlock::evaluate(EvalContext& ctx) const {
    const std::span<double> v = ctx.values;
    Vec3 h{};
    Vec3 h_rate{};
    for (const Slots& r : rotors_) {
        const Vec3 a = Vec3::load(v.subspan(r.axis));
        const double n = norm(a); // zero gives NaN, which stops the run
        const Vec3 u = a / n;
        const Vec3 a_rate = Vec3::load(v.subspan(r.axis_rate));
        const Vec3 u_rate = (a_rate - u * dot(u, a_rate)) / n;
        const double inertia = v[r.inertia];
        const double speed = v[r.speed];
        h += u * (inertia * speed);
        h_rate += u * (v[r.inertia_rate] * speed + inertia * v[r.speed_rate]) +
                  u_rate * (inertia * speed);
    }
    h.store(v.subspan(h_));
    h_rate.store(v.subspan(h_rate_));
}

AdvanceRatioBlock::AdvanceRatioBlock(const VariableTable& vars, const std::string& rotor,
                                     bool position)
    : Block("the advance ratio of rotor '" + rotor + "'") {
    auto read = [&](const std::string& name) {
        const VarRef r = vars.resolve(name, "");
        add_read(r);
        return r.offset;
    };
    const std::string base = "vehicle." + rotor;
    axis_ = read(base + ".axis");
    speed_ = read(base + ".speed");
    diameter_ = read(base + ".diameter");
    vb_ = read("aero.velocity_body");
    if (position) {
        position_ = read(base + ".position");
        cg_ = read("vehicle.center_of_mass");
        w_ = read("aero.angular_velocity");
    }
    out_ = vars.resolve(base + ".advance_ratio", "").offset;
    add_write(vars.resolve(base + ".advance_ratio", ""));
}

void AdvanceRatioBlock::evaluate(EvalContext& ctx) const {
    const std::span<double> v = ctx.values;
    Vec3 air = Vec3::load(v.subspan(vb_));
    if (position_ >= 0) {
        air += cross(Vec3::load(v.subspan(w_)),
                     Vec3::load(v.subspan(position_)) - Vec3::load(v.subspan(cg_)));
    }
    const double along = dot(air, normalized(Vec3::load(v.subspan(axis_))));
    const double nd = std::abs(v[speed_]) / (2.0 * pi) * v[diameter_];
    v[out_] = along / std::max(nd, 1e-9);
}

VariableMassBlock::VariableMassBlock(const VariableTable& vars, std::vector<NozzleSlots> nozzles)
    : Block("the terms of the changing mass"), nozzles_(std::move(nozzles)) {
    for (const char* name : {"state.angular_velocity", "body.c_int_body", "vehicle.center_of_mass",
                             "vehicle.center_of_mass_rate", "vehicle.inertia_rate"}) {
        add_read(vars.resolve(name, ""));
    }
    w_ = slot(vars, "state.angular_velocity");
    c_body_ = slot(vars, "body.c_int_body");
    cm_ = slot(vars, "vehicle.center_of_mass");
    cm_rate_ = slot(vars, "vehicle.center_of_mass_rate");
    inertia_rate_ = slot(vars, "vehicle.inertia_rate");
    for (const NozzleSlots& n : nozzles_) {
        for (const VarRef& r : {n.mass_flow, n.position, n.direction, n.exit_area}) {
            if (r.valid()) {
                add_read(r);
            }
        }
    }
    add_write(vars.resolve("motion.variable_mass_force", ""));
    add_write(vars.resolve("motion.variable_mass_moment", ""));
    force_ = slot(vars, "motion.variable_mass_force");
    moment_ = slot(vars, "motion.variable_mass_moment");
}

void VariableMassBlock::evaluate(EvalContext& ctx) const {
    const std::span<double> v = ctx.values;
    const Vec3 w = Vec3::load(v.subspan(w_));
    const Vec3 c = Vec3::load(v.subspan(cm_));
    const Vec3 c_rate = Vec3::load(v.subspan(cm_rate_));
    Vec3 force{};
    Vec3 moment = (Mat3::load(v.subspan(inertia_rate_)) * w) * -1.0;
    for (const NozzleSlots& n : nozzles_) {
        const double flow = v[n.mass_flow.offset];
        if (flow == 0.0) {
            continue;
        }
        const Vec3 s = Vec3::load(v.subspan(n.position.offset)) - c;
        const Vec3 ws = cross(w, s);
        force -= 2.0 * flow * ws;
        moment -= flow * cross(s, ws);
        moment += flow * cross(s, c_rate);
        if (n.exit_area.valid() && v[n.exit_area.offset] > 0.0) {
            const Vec3 u = n.direction.valid()
                               ? normalized(Vec3::load(v.subspan(n.direction.offset)), Vec3{1.0, 0.0, 0.0})
                               : Vec3{1.0, 0.0, 0.0};
            const double a2 = v[n.exit_area.offset] / pi;
            moment -= flow * (a2 / 4.0) * (w + dot(u, w) * u);
        }
    }
    (Mat3::load(v.subspan(c_body_)) * force).store(v.subspan(force_));
    moment.store(v.subspan(moment_));
}

} // namespace flukt::detail
