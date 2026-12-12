// Turbulence and discrete gusts: the motion of the air that the vehicle flies through, added to
// the wind (docs/turbulence.md).
//
// The turbulence is a field frozen in the air (Taylor's hypothesis, as MIL-F-8785C takes it),
// sampled along the distance the vehicle has flown through the air. Each component is a sum of
// cosines of that distance with random frequencies and phases (the spectral representation of
// a random process), whose amplitudes follow the Dryden or von Karman spectrum. The result is
// smooth, so the adaptive integrators step through it as through any other force, and it
// depends only on the run's seed, not on how the integrator steps.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/random.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/models/turbulence.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>
#include <vector>

namespace flukt {

namespace turbulence {

namespace {

constexpr double foot = 0.3048;
constexpr double pi = std::numbers::pi;

/// MIL-F-8785C, figure 7: the intensity of turbulence (ft/s) against altitude (ft), for seven
/// probabilities of exceedance; as digitised in JSBSim (src/models/atmosphere/FGWinds.cpp).
constexpr std::array<double, 12> table_altitudes{500,   1750,  3750,  7500,  15000, 25000,
                                                 35000, 45000, 55000, 65000, 75000, 80000};
constexpr std::array<double, 7> table_probabilities{2e-1, 1e-1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6};
constexpr std::array<std::array<double, 12>, 7> table_sigma{{
    {3.2, 2.2, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {4.2, 3.6, 3.3, 1.6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {6.6, 6.9, 7.4, 6.7, 4.6, 2.7, 0.4, 0.0, 0.0, 0.0, 0.0, 0.0},
    {8.6, 9.6, 10.6, 10.1, 8.0, 6.6, 5.0, 4.2, 2.7, 0.0, 0.0, 0.0},
    {11.8, 13.0, 16.0, 15.1, 11.6, 9.7, 8.1, 8.2, 7.9, 4.9, 3.2, 2.1},
    {15.6, 17.6, 23.0, 23.6, 22.1, 20.0, 16.0, 15.1, 12.1, 7.9, 6.2, 5.1},
    {18.7, 21.5, 28.4, 30.2, 30.7, 31.0, 25.2, 23.1, 17.5, 10.7, 8.4, 7.2},
}};

int probability_index(double probability) noexcept {
    for (std::size_t i = 0; i < table_probabilities.size(); ++i) {
        if (std::abs(probability - table_probabilities[i]) <= 1e-9 * table_probabilities[i]) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

} // namespace

double longitudinal_spectrum(Form form, double sigma, double length, double omega) noexcept {
    const double s2 = sigma * sigma;
    if (form == Form::dryden) {
        const double x = length * omega;
        return s2 * (2.0 * length / pi) / (1.0 + x * x);
    }
    const double x = von_karman_a * length * omega;
    return s2 * (2.0 * length / pi) / std::pow(1.0 + x * x, 5.0 / 6.0);
}

double transverse_spectrum(Form form, double sigma, double length, double omega) noexcept {
    const double s2 = sigma * sigma;
    if (form == Form::dryden) {
        const double x2 = (length * omega) * (length * omega);
        return s2 * (length / pi) * (1.0 + 3.0 * x2) / ((1.0 + x2) * (1.0 + x2));
    }
    const double x2 = (von_karman_a * length * omega) * (von_karman_a * length * omega);
    return s2 * (length / pi) * (1.0 + (8.0 / 3.0) * x2) / std::pow(1.0 + x2, 11.0 / 6.0);
}

double roll_spectrum(double sigma_w, double length_w, double span, double omega) noexcept {
    const double x = 4.0 * span * omega / pi;
    return sigma_w * sigma_w / length_w * 0.8 * std::cbrt(pi * length_w / (4.0 * span)) /
           (1.0 + x * x);
}

Intensities low_altitude(double altitude, double wind_speed_20ft) noexcept {
    const double h = std::clamp(altitude / foot, 10.0, 1000.0); // ft
    const double d = 0.177 + 0.000823 * h;
    Intensities out;
    const double lu = h / std::pow(d, 1.2) * foot;
    out.length = {lu, lu, h * foot};
    const double sw = 0.1 * wind_speed_20ft;
    const double su = sw / std::pow(d, 0.4);
    out.sigma = {su, su, sw};
    return out;
}

Intensities high_altitude(Form form, double altitude, double probability) {
    const int row = probability_index(probability);
    if (row < 0) {
        throw Error("MIL-F-8785C gives the intensity of turbulence for the probabilities of "
                    "exceedance 0.2, 0.1, 1e-2, 1e-3, 1e-4, 1e-5 and 1e-6");
    }
    const double h = std::clamp(altitude / foot, table_altitudes.front(), table_altitudes.back());
    const auto& s = table_sigma[static_cast<std::size_t>(row)];
    std::size_t i = 0;
    while (i + 2 < table_altitudes.size() && h > table_altitudes[i + 1]) {
        ++i;
    }
    const double f = (h - table_altitudes[i]) / (table_altitudes[i + 1] - table_altitudes[i]);
    const double sigma = (s[i] + f * (s[i + 1] - s[i])) * foot;
    const double length = (form == Form::dryden ? 1750.0 : 2500.0) * foot;
    Intensities out;
    out.sigma = {sigma, sigma, sigma};
    out.length = {length, length, length};
    return out;
}

bool tabulated_probability(double probability) noexcept {
    return probability_index(probability) >= 0;
}

} // namespace turbulence

namespace {

using turbulence::Form;
using turbulence::Intensities;

constexpr double foot = 0.3048;
constexpr double knot = 1852.0 / 3600.0;

/// Reads and writes by name, like the other model blocks.
class GustBlock : public Block {
protected:
    explicit GustBlock(const ModelContext& c) : Block("model '" + c.name() + "'"), c_(&c) {}
    int param(std::string_view p) {
        const VarRef r = c_->param(p);
        add_read(r);
        return r.offset;
    }
    int var(std::string_view name) {
        const VarRef r = c_->var(name);
        add_read(r);
        return r.offset;
    }
    int output(std::string_view o) {
        const VarRef r = c_->output(o);
        add_write(r);
        return r.offset;
    }
    /// The vehicle's velocity relative to the mean air (the wind, without gusts), north-east-down.
    /// Gusts do not read the body's attitude: a body that points along the air velocity, which
    /// includes them, would otherwise depend on itself.
    void air_inputs() {
        ground_ned_ = var("geo.velocity_ned");
        c_int_ned_ = var("frame.c_int_ned");
        if (c_->has_var("wind.velocity")) {
            wind_ = var("wind.velocity");
        }
    }
    Vec3 air_ned(std::span<const double> v, const Mat3& c_int_ned) const {
        Vec3 air = Vec3::load(v.subspan(ground_ned_));
        if (wind_ >= 0) {
            air -= transpose_times(c_int_ned, Vec3::load(v.subspan(wind_)));
        }
        return air;
    }
    /// The axes of the flight path, north-east-down: x along the velocity relative to the mean
    /// air, y horizontal to its right, z completing them (down in level flight). Straight up or
    /// down, y points east; at rest, the axes are north, east and down.
    static Mat3 path_axes(const Vec3& air) {
        const double speed = norm(air);
        if (!(speed > 0.0)) {
            return Mat3::identity();
        }
        const Vec3 x = air / speed;
        Vec3 y = cross(Vec3{0.0, 0.0, 1.0}, x);
        const double n = norm(y);
        y = n > 1e-12 ? y / n : Vec3{0.0, 1.0, 0.0};
        return Mat3::from_columns(x, y, cross(x, y));
    }
    const ModelContext& context() const { return *c_; }

    int ground_ned_ = -1, c_int_ned_ = -1, wind_ = -1;

private:
    const ModelContext* c_;
};

std::vector<OutputSpec> gust_outputs() {
    return {{"velocity", Shape::vec3, "m/s",
             "Velocity of the air in the gust or turbulence, integration frame; added to the "
             "wind"},
            {"angular_velocity", Shape::vec3, "rad/s",
             "Rotation of the air, integration frame: about the flight path p = dw/dy, across "
             "it q = -dw/dx and r = dv/dx; the vehicle's rotation relative to the air is its "
             "own less this"},
            {"speed", Shape::scalar, "m/s",
             "Speed of the vehicle through the air, without gusts: the rate of distance"}};
}

// ---------------------------------------------------------------------------------------------
// Turbulence

class TurbulenceBlock final : public GustBlock {
public:
    TurbulenceBlock(const ModelContext& c) : GustBlock(c) {
        const json& o = c.options();
        form_ = o.at("spectrum") == "dryden" ? Form::dryden : Form::von_karman;
        custom_ = o.at("intensity") == "custom";
        const std::string severity = o.at("severity").get<std::string>();
        const json& p = o.at("probability_of_exceedance");
        if (p.is_null()) {
            probability_ = severity == "light" ? 1e-2 : severity == "moderate" ? 1e-3 : 1e-5;
        } else {
            if (!p.is_number() || !turbulence::tabulated_probability(p.get<double>())) {
                throw ConfigError(c.where() + ".probability_of_exceedance",
                                  "MIL-F-8785C gives the intensity of turbulence for the "
                                  "probabilities of exceedance 0.2, 0.1, 1e-2, 1e-3, 1e-4, 1e-5 "
                                  "and 1e-6");
            }
            probability_ = p.get<double>();
        }
        default_w20_ = (severity == "light" ? 15.0 : severity == "moderate" ? 30.0 : 45.0) * knot;
        const json& span = o.at("span");
        if (!span.is_null()) {
            if (!span.is_number() || !(span.get<double>() > 0.0)) {
                throw ConfigError(c.where() + ".span", "expected the vehicle's span in metres");
            }
            span_ = span.get<double>();
        }
        auto positive = [&](const char* key) {
            const json& x = o.at(key);
            if (!x.is_number() || !(x.get<double>() > 0.0)) {
                throw ConfigError(c.where() + "." + key, "expected a positive number");
            }
            return x.get<double>();
        };
        const double shortest = positive("shortest_wavelength");
        const double longest = positive("longest_wavelength");
        const double per_decade = positive("lines_per_decade");
        if (!(longest > shortest)) {
            throw ConfigError(c.where() + ".longest_wavelength",
                              "must be longer than the shortest wavelength");
        }
        const double low = 2.0 * std::numbers::pi / longest;
        const double high = 2.0 * std::numbers::pi / shortest;
        lines_ = static_cast<int>(std::ceil(std::log10(high / low) * per_decade));
        if (lines_ < 1 || lines_ > 100000) {
            throw ConfigError(c.where() + ".lines_per_decade", "gives too many or too few lines");
        }
        edges_.resize(static_cast<std::size_t>(lines_) + 1);
        for (int k = 0; k <= lines_; ++k) {
            edges_[static_cast<std::size_t>(k)] =
                low * std::pow(high / low, static_cast<double>(k) / lines_);
        }
        stream_ = o.at("stream").is_null() ? c.name() : o.at("stream").get<std::string>();

        if (custom_) {
            if (!c.is_set("sigma") || !c.is_set("scale_length")) {
                throw ConfigError(c.where(), "custom turbulence needs \"sigma\" and "
                                             "\"scale_length\": the intensities and scale "
                                             "lengths of u, v and w along the flight path's axes");
            }
            sigma_ = param("sigma");
            length_ = param("scale_length");
        } else {
            if (c.is_set("wind_speed_20ft")) {
                w20_ = param("wind_speed_20ft");
            }
            from_ = param("from_direction");
            altitude_ = var("geo.altitude");
        }
        air_inputs();
        seed_ = var("random.seed");
        distance_ = var(c.name() + ".distance");
        velocity_ = output("velocity");
        rates_ = output("angular_velocity");
        speed_ = output("speed");
        velocity_path_ = output("velocity_path");
        sigma_out_ = output("intensity");
        length_out_ = output("scale_lengths");
        // The frequencies and phases of the run, worked out when its seed is first seen.
        set_memory_size(1 + 8 * lines_);
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c_int_ned = Mat3::load(v.subspan(c_int_ned_));
        const Vec3 air = air_ned(v, c_int_ned);
        const Mat3 path = path_axes(air);
        v[speed_] = norm(air);
        const double s = v[distance_];
        const std::uint64_t seed = rng::seed_of(v[seed_]);
        const double* lines = prepare(memory(ctx).data(), seed);

        Vec3 velocity_ned{};
        Vec3 rates{};
        Vec3 sigma{}, length{};
        auto add = [&](const Intensities& in, const Mat3& axes, double weight) {
            if (weight <= 0.0) {
                return;
            }
            const Field f = field(in, s, seed, lines);
            velocity_ned += weight * (axes * f.velocity);
            // The rotation about the path's axes, from the derivatives along it.
            const Vec3 dq = transpose_times(path, axes * f.dq);
            const Vec3 dr = transpose_times(path, axes * f.dr);
            rates += weight * Vec3{f.p, -dq.z, dr.y};
            sigma += weight * Vec3{in.sigma[0], in.sigma[1], in.sigma[2]};
            length += weight * Vec3{in.length[0], in.length[1], in.length[2]};
        };
        if (custom_) {
            Intensities in;
            const Vec3 sg = Vec3::load(v.subspan(sigma_));
            const Vec3 ln = Vec3::load(v.subspan(length_));
            in.sigma = {sg.x, sg.y, sg.z};
            in.length = {ln.x, ln.y, ln.z};
            add(in, path, 1.0);
        } else {
            // Low altitude: along the mean wind, across it, and down; from 2000 ft: along the
            // flight path's axes; in between, both, weighted by altitude.
            const double h_ft = v[altitude_] / foot;
            const double high = std::clamp((h_ft - 1000.0) / 1000.0, 0.0, 1.0);
            const double w20 = w20_ >= 0 ? v[w20_] : default_w20_;
            const double to = v[from_] + std::numbers::pi;
            const Mat3 wind_axes =
                Mat3::from_columns(Vec3{std::cos(to), std::sin(to), 0.0},
                                   Vec3{-std::sin(to), std::cos(to), 0.0}, Vec3{0.0, 0.0, 1.0});
            add(turbulence::low_altitude(v[altitude_], w20), wind_axes, 1.0 - high);
            if (high > 0.0) {
                add(turbulence::high_altitude(form_, std::max(v[altitude_], 2000.0 * foot),
                                              probability_),
                    path, high);
            }
        }
        (c_int_ned * velocity_ned).store(v.subspan(velocity_));
        transpose_times(path, velocity_ned).store(v.subspan(velocity_path_));
        (c_int_ned * (path * rates)).store(v.subspan(rates_));
        sigma.store(v.subspan(sigma_out_));
        length.store(v.subspan(length_out_));
    }

private:
    /// The velocity of one set of intensities along its three axes, the derivatives along the
    /// path that make the pitching (dq) and yawing (dr) gusts, and the rolling gust p.
    struct Field {
        Vec3 velocity, dq, dr;
        double p = 0.0;
    };

    /// The frequency and phase of line k of component c (u, v, w, p).
    void line(std::uint64_t seed, int c, int k, double& omega, double& phase) const {
        const std::uint64_t key =
            rng::substream(rng::stream(seed, stream_), static_cast<std::uint64_t>(c));
        const auto i = static_cast<std::size_t>(k);
        const double u1 = rng::uniform(key, 2 * static_cast<std::uint64_t>(k));
        const double u2 = rng::uniform(key, 2 * static_cast<std::uint64_t>(k) + 1);
        omega = edges_[i] * std::pow(edges_[i + 1] / edges_[i], u1);
        phase = 2.0 * std::numbers::pi * u2;
    }

    /// The lines of the run in the block's memory, worked out once per seed; null without
    /// memory, when each evaluation works them out again.
    const double* prepare(double* memory, std::uint64_t seed) const {
        if (memory == nullptr) {
            return nullptr;
        }
        const double tag = static_cast<double>(seed) + 1.0;
        if (memory[0] != tag) {
            for (int c = 0; c < 4; ++c) {
                for (int k = 0; k < lines_; ++k) {
                    double* m = memory + 1 + 2 * (c * lines_ + k);
                    line(seed, c, k, m[0], m[1]);
                }
            }
            memory[0] = tag;
        }
        return memory + 1;
    }

    Field field(const Intensities& in, double s, std::uint64_t seed, const double* lines) const {
        Field out;
        const double cq = 4.0 * span_ / std::numbers::pi;
        const double cr = 3.0 * span_ / std::numbers::pi;
        const bool rotating = span_ > 0.0;
        double velocity[3] = {0.0, 0.0, 0.0}, dq[3] = {0.0, 0.0, 0.0}, dr[3] = {0.0, 0.0, 0.0};
        for (int c = 0; c < 3; ++c) {
            const double sigma = in.sigma[static_cast<std::size_t>(c)];
            const double length = in.length[static_cast<std::size_t>(c)];
            if (!(sigma > 0.0) || !(length > 0.0)) {
                continue;
            }
            for (int k = 0; k < lines_; ++k) {
                double omega = 0.0, phase = 0.0;
                if (lines != nullptr) {
                    omega = lines[2 * (c * lines_ + k)];
                    phase = lines[2 * (c * lines_ + k) + 1];
                } else {
                    line(seed, c, k, omega, phase);
                }
                const auto i = static_cast<std::size_t>(k);
                const double phi =
                    c == 0 ? turbulence::longitudinal_spectrum(form_, sigma, length, omega)
                           : turbulence::transverse_spectrum(form_, sigma, length, omega);
                const double a = std::sqrt(2.0 * phi * (edges_[i + 1] - edges_[i]));
                const double psi = omega * s + phase;
                const double cs = std::cos(psi), sn = std::sin(psi);
                velocity[c] += a * cs;
                if (rotating) {
                    // The derivative along the path through the airframe's averaging filter,
                    // j Omega / (1 + j c Omega), as MIL-F-8785C's q and r spectra prescribe.
                    const double xq = cq * omega, xr = cr * omega;
                    dq[c] += a * omega * (xq * cs - sn) / (1.0 + xq * xq);
                    dr[c] += a * omega * (xr * cs - sn) / (1.0 + xr * xr);
                }
            }
        }
        out.velocity = {velocity[0], velocity[1], velocity[2]};
        out.dq = {dq[0], dq[1], dq[2]};
        out.dr = {dr[0], dr[1], dr[2]};
        if (rotating && in.sigma[2] > 0.0 && in.length[2] > 0.0) {
            for (int k = 0; k < lines_; ++k) {
                double omega = 0.0, phase = 0.0;
                if (lines != nullptr) {
                    omega = lines[2 * (3 * lines_ + k)];
                    phase = lines[2 * (3 * lines_ + k) + 1];
                } else {
                    line(seed, 3, k, omega, phase);
                }
                const auto i = static_cast<std::size_t>(k);
                const double phi =
                    turbulence::roll_spectrum(in.sigma[2], in.length[2], span_, omega);
                out.p += std::sqrt(2.0 * phi * (edges_[i + 1] - edges_[i])) *
                         std::cos(omega * s + phase);
            }
        }
        return out;
    }

    Form form_ = Form::von_karman;
    bool custom_ = false;
    double probability_ = 1e-2;
    double default_w20_ = 0.0;
    double span_ = 0.0;
    int lines_ = 0;
    std::vector<double> edges_;
    std::string stream_;
    int sigma_ = -1, length_ = -1, w20_ = -1, from_ = -1, altitude_ = -1;
    int seed_ = -1, distance_ = -1;
    int velocity_ = -1, rates_ = -1, speed_ = -1, velocity_path_ = -1, sigma_out_ = -1,
        length_out_ = -1;
};

class Turbulence final : public ModelType {
public:
    std::string type() const override { return "turbulence"; }
    ModelRole role() const override { return ModelRole::gust; }
    std::string description() const override {
        return "Atmospheric turbulence as MIL-F-8785C defines it, with the Dryden or von Karman "
               "spectrum: velocities along and across the flight path and, with the vehicle's "
               "span, the rotation of the air. A field frozen in the air, sampled along the "
               "distance flown through it; each run's realisation follows from its seed "
               "(random.seed). See turbulence.md.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"wind_speed_20ft", Shape::scalar, nullptr, "m/s",
                 "Wind speed 20 ft (6 m) above the ground, which sets the low-altitude "
                 "intensities; default from the severity: 15, 30 or 45 knots"},
                {"from_direction", Shape::scalar, 0.0, "rad",
                 "Direction the mean wind blows from, clockwise from north: the axes of the "
                 "low-altitude model"},
                {"sigma", Shape::vec3, nullptr, "m/s",
                 "Intensities of u, v and w along the flight path's axes (custom intensity)"},
                {"scale_length", Shape::vec3, nullptr, "m",
                 "Scale lengths of u, v and w (custom intensity)"}};
    }
    std::vector<OptionSpec> options() const override {
        return {
            {"spectrum", "von_karman", false, {"von_karman", "dryden"}, "The form of the spectra"},
            {"intensity",
             "mil_f_8785c",
             false,
             {"mil_f_8785c", "custom"},
             "Intensities and scale lengths from MIL-F-8785C by altitude, or given"},
            {"severity",
             "light",
             false,
             {"light", "moderate", "severe"},
             "Sets the defaults of the wind speed at 20 ft and the probability of exceedance"},
            {"probability_of_exceedance",
             nullptr,
             false,
             {},
             "For the intensity from 2000 ft: 0.2, 0.1, 1e-2, 1e-3, 1e-4, 1e-5 or 1e-6; "
             "default from the severity: 1e-2, 1e-3 or 1e-5"},
            {"span",
             nullptr,
             false,
             {},
             "The vehicle's span in metres; with it, the rotation of the air"},
            {"shortest_wavelength",
             10.0,
             false,
             {},
             "The shortest wavelength of the turbulence, in metres"},
            {"longest_wavelength",
             1000000.0,
             false,
             {},
             "The longest wavelength of the turbulence, in metres"},
            {"lines_per_decade",
             20,
             false,
             {},
             "Spectral lines per factor of ten in wavelength, per component"},
            {"stream", nullptr, false, {}, "Name of the random stream; default the model's name"}};
    }
    std::vector<OutputSpec> outputs() const override {
        std::vector<OutputSpec> out = gust_outputs();
        out.push_back({"velocity_path", Shape::vec3, "m/s",
                       "Velocity of the air in the turbulence along the flight path's axes: u "
                       "along it, v to its right, w completing them (down in level flight)"});
        out.push_back(
            {"intensity", Shape::vec3, "m/s", "Intensities (sigma) of u, v and w at the vehicle"});
        out.push_back(
            {"scale_lengths", Shape::vec3, "m", "Scale lengths of u, v and w at the vehicle"});
        return out;
    }
    std::vector<StateSpec> states(const json&, const std::string&) const override {
        return {{"distance", "speed", 0.0, "m",
                 "Distance flown through the air, along which the turbulence is sampled"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<TurbulenceBlock>(c);
    }
};

// ---------------------------------------------------------------------------------------------
// Discrete gust

class DiscreteGustBlock final : public GustBlock {
public:
    DiscreteGustBlock(const ModelContext& c) : GustBlock(c) {
        const json& o = c.options();
        path_ = o.at("frame") == "path";
        pulse_ = o.at("shape") == "pulse";
        amplitude_ = param("amplitude");
        length_ = param("length");
        start_ = param("start");
        time_ = var("time");
        air_inputs();
        distance_ = var(c.name() + ".distance");
        velocity_ = output("velocity");
        rates_ = output("angular_velocity");
        speed_ = output("speed");
        since_ = output("time_since_start");
        add_kink(context().output("time_since_start"));
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<double> v = ctx.values;
        const Mat3 c_int_ned = Mat3::load(v.subspan(c_int_ned_));
        const double since = v[time_] - v[start_];
        v[since_] = since;
        v[speed_] = since >= 0.0 ? norm(air_ned(v, c_int_ned)) : 0.0;
        const double x = v[distance_];
        const double d = v[length_];
        double g = 0.0;
        if (x > 0.0 && d > 0.0) {
            if (x < (pulse_ ? 2.0 * d : d)) {
                g = 0.5 * (1.0 - std::cos(std::numbers::pi * x / d));
            } else {
                g = pulse_ ? 0.0 : 1.0;
            }
        }
        const Vec3 a = g * Vec3::load(v.subspan(amplitude_));
        const Vec3 ned = path_ ? path_axes(air_ned(v, c_int_ned)) * a : a;
        (c_int_ned * ned).store(v.subspan(velocity_));
        Vec3{}.store(v.subspan(rates_));
    }

private:
    bool path_ = false, pulse_ = true;
    int amplitude_ = -1, length_ = -1, start_ = -1, time_ = -1, distance_ = -1;
    int velocity_ = -1, rates_ = -1, speed_ = -1, since_ = -1;
};

class DiscreteGust final : public ModelType {
public:
    std::string type() const override { return "discrete_gust"; }
    ModelRole role() const override { return ModelRole::gust; }
    std::string description() const override {
        return "A discrete gust of one-minus-cosine shape: the air's velocity rises as "
               "(1 - cos(pi x / length)) / 2 of the amplitude over the distance x flown into "
               "it, and then holds (MIL-F-8785C) or falls back over the same length.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup&) const override {
        return {{"amplitude", Shape::vec3, nullptr, "m/s",
                 "The gust's full velocity, in the frame of \"frame\""},
                {"length", Shape::scalar, nullptr, "m",
                 "Distance over which the gust rises to its full velocity"},
                {"start", Shape::scalar, 0.0, "s", "Time at which the vehicle enters the gust"}};
    }
    std::vector<OptionSpec> options() const override {
        return {{"frame",
                 "ned",
                 false,
                 {"ned", "path"},
                 "The amplitude's frame: north-east-down, or the flight path's axes (x along "
                 "it, y to its right, z completing them)"},
                {"shape",
                 "pulse",
                 false,
                 {"pulse", "ramp"},
                 "pulse: rises and falls back over twice the length; ramp: rises and holds"}};
    }
    std::vector<OutputSpec> outputs() const override {
        std::vector<OutputSpec> out = gust_outputs();
        out.push_back({"time_since_start", Shape::scalar, "s", "Time since entering the gust"});
        return out;
    }
    std::vector<StateSpec> states(const json&, const std::string&) const override {
        return {{"distance", "speed", 0.0, "m", "Distance flown into the gust through the air"}};
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        return std::make_unique<DiscreteGustBlock>(c);
    }
};

} // namespace

void register_turbulence_models(ModelRegistry& r) {
    r.add(std::make_shared<Turbulence>());
    r.add(std::make_shared<DiscreteGust>());
}

} // namespace flukt
