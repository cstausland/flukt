// Atmospheric entry: the air of Mars, and the heating of a vehicle's nose.

#include <flukt/core/error.hpp>
#include <flukt/models/registry.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace flukt {

namespace {

// ---------------------------------------------------------------------------------------------
// Mars

/// NASA Glenn Research Center's fit to the Martian atmosphere: pressure falling exponentially
/// with a scale height of 11.1 km, the temperature linear in altitude in two layers that meet
/// at 7 km. The fit's temperature falls through absolute zero at 112 km; it is held from where it
/// reaches a minimum.
class MarsBlock final : public Block {
public:
    explicit MarsBlock(const ModelContext& c) : Block("model '" + c.name() + "'") {
        auto read = [&](const VarRef& r) {
            add_read(r);
            return r.offset;
        };
        auto write = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        h_ = read(c.var("geo.altitude"));
        p0_ = read(c.param("surface_pressure"));
        t_min_ = read(c.param("minimum_temperature"));
        gamma_ = read(c.param("gamma"));
        r_ = read(c.param("gas_constant"));
        rho_ = write("density");
        p_ = write("pressure");
        t_ = write("temperature");
        a_ = write("speed_of_sound");
        layer_ = write("layer_edge");
        floor_ = write("minimum_edge");
        add_kink(c.output("layer_edge"));
        add_kink(c.output("minimum_edge"));
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double h = v[h_];
        const double celsius = h < 7000.0 ? -31.0 - 0.000998 * h : -23.4 - 0.00222 * h;
        const double fit = celsius + 273.1;
        const double t = std::max(fit, v[t_min_]);
        const double p = v[p0_] * std::exp(-0.00009 * h);
        v[p_] = p;
        v[t_] = t;
        v[rho_] = p / (v[r_] * t);
        v[a_] = std::sqrt(v[gamma_] * v[r_] * t);
        v[layer_] = h - 7000.0;
        v[floor_] = fit - v[t_min_];
    }

private:
    int h_, p0_, t_min_, gamma_, r_, rho_, p_, t_, a_, layer_, floor_;
};

class Mars final : public ModelType {
public:
    std::string type() const override { return "mars"; }
    ModelRole role() const override { return ModelRole::atmosphere; }
    std::string description() const override {
        return "The atmosphere of Mars as NASA Glenn Research Center's engineering fit gives it: "
               "pressure falling exponentially with altitude, the temperature linear in two "
               "layers, held at a minimum above where the fit falls below it.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"surface_pressure", Shape::scalar, 699.0, "Pa",
                 "Pressure at altitude zero (the fit's 0.699 kPa)"},
                {"minimum_temperature", Shape::scalar, 130.0, "K",
                 "The temperature does not fall below this (the fit reaches it at 53 km)"},
                {"gamma", Shape::scalar, 1.29, "", "Ratio of specific heats (carbon dioxide)"},
                {"gas_constant", Shape::scalar, 192.1, "J/kg K",
                 "Specific gas constant (the fit's, for carbon dioxide)"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"density", Shape::scalar, "kg/m^3", "Air density"},
                {"pressure", Shape::scalar, "Pa", "Static pressure"},
                {"temperature", Shape::scalar, "K", "Temperature"},
                {"speed_of_sound", Shape::scalar, "m/s", "Speed of sound"},
                {"layer_edge", Shape::scalar, "m",
                 "Altitude above 7 km, where the fit's two layers meet; the integrator stops "
                 "where it changes sign"},
                {"minimum_edge", Shape::scalar, "K",
                 "The fit's temperature above the minimum; the integrator stops where it "
                 "changes sign"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        if (!f.flat() && f.body.name != "mars") {
            throw ConfigError(where, "the \"mars\" atmosphere describes the air of Mars, and the "
                                     "central body is " +
                                         f.body.name);
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<MarsBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Heating at the stagnation point

/// The convective heat flux at the stagnation point of a blunt nose, after Sutton and Graves
/// (1971): q = k sqrt(rho / R) V^3, with k of the atmosphere's gases.
class StagnationHeatingBlock final : public Block {
public:
    explicit StagnationHeatingBlock(const ModelContext& c) : Block("model '" + c.name() + "'") {
        auto read = [&](const VarRef& r) {
            add_read(r);
            return r.offset;
        };
        auto write = [&](const char* o) {
            const VarRef r = c.output(o);
            add_write(r);
            return r.offset;
        };
        rho_ = read(c.var("atmosphere.density"));
        speed_ = read(c.var("aero.airspeed"));
        radius_ = read(c.param("nose_radius"));
        k_ = read(c.param("coefficient"));
        q_ = write("heat_flux");
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const double speed = v[speed_];
        v[q_] = v[k_] * std::sqrt(std::max(v[rho_], 0.0) / v[radius_]) * speed * speed * speed;
    }

private:
    int rho_, speed_, radius_, k_, q_;
};

class StagnationHeating final : public ModelType {
public:
    std::string type() const override { return "stagnation_heating"; }
    ModelRole role() const override { return ModelRole::other; }
    std::string description() const override {
        return "The convective heat flux at the stagnation point of a blunt nose (Sutton and "
               "Graves), and the heat load, its integral over time.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        // Sutton and Graves's constants for the air of the Earth and the carbon dioxide and
        // nitrogen of Mars.
        json k;
        if (f.flat() || f.body.earth()) {
            k = 1.7415e-4;
        } else if (f.body.name == "mars") {
            k = 1.9027e-4;
        }
        return {{"nose_radius", Shape::scalar, nullptr, "m", "Radius of the nose's curvature"},
                {"coefficient", Shape::scalar, k, "kg^0.5/m",
                 "Sutton and Graves's constant of the atmosphere: 1.7415e-4 for the Earth, "
                 "1.9027e-4 for Mars (the defaults there)"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"heat_flux", Shape::scalar, "W/m^2",
                 "Convective heat flux at the stagnation point, into a cold wall"}};
    }
    std::vector<StateSpec> states(const json&, const std::string&) const override {
        return {{"heat_load", "heat_flux", 0.0, "J/m^2",
                 "The heat flux integrated over time since the start"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        if (!c.has_var("atmosphere.density")) {
            throw ConfigError(c.where(), "stagnation heating needs an atmosphere model");
        }
        return std::make_unique<StagnationHeatingBlock>(c);
    }
};

} // namespace

void register_entry_models(ModelRegistry& registry) {
    registry.add(std::make_shared<Mars>());
    registry.add(std::make_shared<StagnationHeating>());
}

} // namespace flukt
