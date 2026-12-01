// Tides of the Earth's gravity field, as IERS Conventions (2010) chapter 6 gives them: the solid
// Earth tides raised by the Sun and the Moon (section 6.2), the ocean tides of FES2004 (6.3),
// and the solid Earth and ocean pole tides (6.4 and 6.5). Each changes the coefficients of the
// field, whose acceleration is summed like that of the gravity field itself.

#include "harmonic_sum.hpp"
#include "tides_data.hpp"

#include <flukt/core/error.hpp>
#include <flukt/frames/bodies.hpp>
#include <flukt/frames/ephemeris.hpp>
#include <flukt/frames/orientation.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/registry.hpp>
#include <flukt/time/time.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <locale>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#if FLUKT_WITH_ERFA
#include <erfa.h>
#endif

namespace flukt {

namespace {

using detail::harmonic_index;
using detail::HarmonicSum;

constexpr double pi = std::numbers::pi;
constexpr double arcsec = pi / (180.0 * 3600.0);

/// Doodson's fundamental arguments (tau, s, h, p, N', ps) in rad, from the fundamental
/// arguments of nutation theory and Greenwich mean sidereal time (IERS Conventions 2010,
/// chapters 5 and 6): tau = GMST + pi - s, s = F + Omega, h = s - D, p = s - l, N' = -Omega,
/// ps = s - D - l'.
std::array<double, 6> doodson_arguments(const JulianDate& tt, const JulianDate& ut1) noexcept {
#if FLUKT_WITH_ERFA
    const double t = ((tt.day - 2451545.0) + tt.fraction) / 36525.0;
    const double l = eraFal03(t), lp = eraFalp03(t), f = eraFaf03(t), d = eraFad03(t);
    const double om = eraFaom03(t);
    const double gmst = eraGmst06(ut1.day, ut1.fraction, tt.day, tt.fraction);
    const double s = f + om;
    return {gmst + pi - s, s, s - d, s - l, -om, s - d - lp};
#else
    (void)tt;
    (void)ut1;
    return {};
#endif
}

double argument(const std::array<int, 6>& n, const std::array<double, 6>& beta) noexcept {
    double theta = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        theta += n[i] * beta[i];
    }
    return theta;
}

/// The wobble variables (m1, m2) of the pole tides in arcseconds: the offset of the rotation
/// pole (polar motion xp, yp) from a conventional pole (IERS Conventions 2010, section 7.1.4).
/// By default the secular pole of the update of 2018: xs = 55.0 + 1.677 t, ys = 320.5 + 3.460 t
/// milliarcseconds, t in Julian years from 2000. With `mean_pole_2010`, the mean pole of the
/// conventions as first published (Table 7.7): cubic to 2010, linear after.
void wobble(const BodyOrientation::Values& d, const JulianDate& tt, bool mean_pole_2010, double& m1,
            double& m2) {
    const double t = ((tt.day - 2451545.0) + tt.fraction) / 365.25;
    double xs = 55.0 + 1.677 * t, ys = 320.5 + 3.460 * t;
    if (mean_pole_2010) {
        // To 2010-01-01T00:00 TT, which is 3652.5 days after J2000.
        if (t <= 3652.5 / 365.25) {
            xs = 55.974 + t * (1.8243 + t * (0.18413 + t * 0.007024));
            ys = 346.346 + t * (1.7896 + t * (-0.10729 + t * -0.000908));
        } else {
            xs = 23.513 + 7.6141 * t;
            ys = 358.891 - 0.6287 * t;
        }
    }
    m1 = d.x / arcsec - xs / 1000.0;
    m2 = -(d.y / arcsec - ys / 1000.0);
}

/// What the tide models share: the dates, the position in the Earth-fixed frame, and the sum
/// of a field of tidal changes to the coefficients.
class TideBlock : public Block {
protected:
    TideBlock(const ModelContext& c, int degree, int order, int extra_memory)
        : Block("model '" + c.name() + "'"), sum_(degree, order), epoch_(*c.frames().epoch),
          orientation_(c.frames().orientation), extra_(extra_memory) {
        auto read = [&](std::string_view name) {
            const VarRef r = c.var(name);
            add_read(r);
            return r.offset;
        };
        time_ = read("time");
        position_ = read("state.position");
        if (c.frames().frame == IntegrationFrame::inertial) {
            c_int_fixed_ = read("frame.c_int_fixed");
        }
        mu_ = c.param("mu").offset;
        add_read(c.param("mu"));
        radius_ = c.param("radius").offset;
        add_read(c.param("radius"));
        out_ = c.output("acceleration").offset;
        add_write(c.output("acceleration"));
        set_memory_size(extra_ + static_cast<int>(sum_.scratch_size() + 2 * sum_.size()));
    }

    /// The dates at simulation time t.
    void dates(double t, JulianDate& tt, JulianDate& ut1) const noexcept {
        tt = epoch_.tt.plus_seconds(t);
        ut1 = epoch_.tai.plus_seconds(t + orientation_->ut1_minus_tai(t));
    }

    /// The coefficient arrays, zeroed, in the run's memory after the derived block's own.
    void arrays(EvalContext& ctx, double*& c, double*& s) const noexcept {
        double* m = memory(ctx).data() + extra_;
        c = m + sum_.scratch_size();
        s = c + sum_.size();
        std::fill(c, c + 2 * sum_.size(), 0.0);
    }

    /// Writes the acceleration of the coefficients c and s at the vehicle.
    void finish(EvalContext& ctx, const double* c, const double* s) const noexcept {
        const std::span<double> v = ctx.values;
        Vec3 r = Vec3::load(v.subspan(position_));
        Mat3 cf = Mat3::identity();
        if (c_int_fixed_ >= 0) {
            cf = Mat3::load(v.subspan(c_int_fixed_));
            r = transpose_times(cf, r);
        }
        Vec3 a = sum_.acceleration(c, s, r, v[mu_], v[radius_], memory(ctx).data() + extra_);
        if (c_int_fixed_ >= 0) {
            a = cf * a;
        }
        a.store(v.subspan(out_));
    }

    HarmonicSum sum_;
    Epoch epoch_;
    std::shared_ptr<const BodyOrientation> orientation_;
    int extra_;
    int time_ = 0, position_ = 0, c_int_fixed_ = -1, mu_ = 0, radius_ = 0, out_ = 0;
};

// ---------------------------------------------------------------------------------------------
// Solid Earth tides

/// Nominal Love numbers of the anelastic Earth (Table 6.3): k_nm (real and imaginary parts)
/// for n = 2, 3, and k(+)_2m.
constexpr double k_real[4][4] = {
    {}, {}, {0.30190, 0.29830, 0.30102, 0.0}, {0.093, 0.093, 0.093, 0.094}};
constexpr double k_imaginary[4][4] = {{}, {}, {0.0, -0.00144, -0.00130, 0.0}, {}};
constexpr double k_plus[3] = {-0.00089, -0.00080, -0.00057};

class SolidTidesBlock final : public TideBlock {
public:
    SolidTidesBlock(const ModelContext& c, bool zero_tide, bool pole_tide, bool mean_pole_2010,
                    double interval)
        : TideBlock(c, 4, 4, 2 * EphemerisTrack::memory_doubles), zero_tide_(zero_tide),
          pole_tide_(pole_tide && c.frames().orientation->has_polar_motion()),
          mean_pole_2010_(mean_pole_2010) {
        const FrameSetup& f = c.frames();
        const BodyData& earth = *f.body.data;
        try {
            for (const char* name : {"sun", "moon"}) {
                const BodyData& b = *find_body(name);
                tracks_.emplace_back(f.ephemeris, b, earth, *f.epoch, interval);
                gm_.push_back(b.gm);
            }
        } catch (const Error& e) {
            throw ConfigError(c.where(), e.what());
        }
        to_inertial_ = f.orientation->icrf_from_inertial();
        to_inertial_ = transpose(to_inertial_);
        const VarRef r = c.var("frame.c_inertial_fixed");
        add_read(r);
        c_inertial_fixed_ = r.offset;
    }

    void evaluate(EvalContext& ctx) const override {
        const std::span<const double> v = ctx.values;
        const double t = v[time_];
        double* dc = nullptr;
        double* ds = nullptr;
        arrays(ctx, dc, ds);
        const double mu = v[mu_], radius = v[radius_];
        const Mat3 c = Mat3::load(v.subspan(c_inertial_fixed_));
        // Step 1: the frequency-independent part, equations (6.6) and (6.7).
        for (std::size_t j = 0; j < tracks_.size(); ++j) {
            const std::span<double> track_memory = memory(ctx).subspan(
                j * EphemerisTrack::memory_doubles, EphemerisTrack::memory_doubles);
            const Vec3 p =
                transpose_times(c, to_inertial_ * tracks_[j].position(t, track_memory, ctx.error));
            const double rho = std::sqrt(p.x * p.x + p.y * p.y);
            const double r = std::sqrt(rho * rho + p.z * p.z);
            const double sp = p.z / r, cp = rho / r;
            const double lambda = std::atan2(p.y, p.x);
            // Normalized associated Legendre functions of the latitude.
            double pnm[4][4] = {};
            pnm[2][0] = std::sqrt(5.0) * 0.5 * (3.0 * sp * sp - 1.0);
            pnm[2][1] = std::sqrt(15.0) * sp * cp;
            pnm[2][2] = std::sqrt(15.0) * 0.5 * cp * cp;
            pnm[3][0] = std::sqrt(7.0) * 0.5 * (5.0 * sp * sp - 3.0) * sp;
            pnm[3][1] = std::sqrt(42.0) * 0.25 * (5.0 * sp * sp - 1.0) * cp;
            pnm[3][2] = std::sqrt(105.0) * 0.5 * sp * cp * cp;
            pnm[3][3] = std::sqrt(70.0) * 0.25 * cp * cp * cp;
            const double ratio = radius / r;
            const double f = gm_[j] / mu;
            for (int n = 2; n <= 3; ++n) {
                const double scale = f * std::pow(ratio, n + 1) / (2 * n + 1);
                for (int m = 0; m <= n; ++m) {
                    const double a = scale * pnm[n][m];
                    const double cm = std::cos(m * lambda), sm = std::sin(m * lambda);
                    const double kr = k_real[n][m], ki = k_imaginary[n][m];
                    dc[harmonic_index(n, m)] += kr * a * cm + ki * a * sm;
                    ds[harmonic_index(n, m)] += kr * a * sm - ki * a * cm;
                    if (n == 2) {
                        // Degree 4 through k(+), equation (6.7).
                        dc[harmonic_index(4, m)] += k_plus[m] * a * cm;
                        ds[harmonic_index(4, m)] += k_plus[m] * a * sm;
                    }
                }
            }
        }
        // Step 2: corrections for the frequency dependence of the Love numbers, (6.8a, b).
        JulianDate tt, ut1;
        dates(t, tt, ut1);
        const std::array<double, 6> beta = doodson_arguments(tt, ut1);
        constexpr double pico = 1.0e-12;
        for (const tides::FrequencyTerm& k : tides::k20_terms) {
            const double theta = argument(k.doodson, beta);
            dc[harmonic_index(2, 0)] += pico * (k.ip * std::cos(theta) - k.op * std::sin(theta));
        }
        for (const tides::FrequencyTerm& k : tides::k21_terms) {
            const double theta = argument(k.doodson, beta);
            const double cs = std::cos(theta), sn = std::sin(theta);
            dc[harmonic_index(2, 1)] += pico * (k.ip * sn + k.op * cs);
            ds[harmonic_index(2, 1)] += pico * (k.ip * cs - k.op * sn);
        }
        for (const tides::FrequencyTerm& k : tides::k22_terms) {
            const double theta = argument(k.doodson, beta);
            dc[harmonic_index(2, 2)] += pico * k.ip * std::cos(theta);
            ds[harmonic_index(2, 2)] -= pico * k.ip * std::sin(theta);
        }
        // Step 3: a zero-tide field already holds the permanent tide, (6.13) and (6.14).
        if (zero_tide_) {
            dc[harmonic_index(2, 0)] -= 4.4228e-8 * -0.31460 * k_real[2][0];
        }
        // The solid Earth pole tide, section 6.4.
        if (pole_tide_) {
            double m1 = 0.0, m2 = 0.0;
            wobble(orientation_->data_at(t), tt, mean_pole_2010_, m1, m2);
            dc[harmonic_index(2, 1)] += -1.333e-9 * (m1 + 0.0115 * m2);
            ds[harmonic_index(2, 1)] += -1.333e-9 * (m2 - 0.0115 * m1);
        }
        finish(ctx, dc, ds);
    }

private:
    bool zero_tide_, pole_tide_, mean_pole_2010_;
    std::vector<EphemerisTrack> tracks_;
    std::vector<double> gm_;
    Mat3 to_inertial_ = Mat3::identity();
    int c_inertial_fixed_ = 0;
};

std::vector<ParamSpec> tide_parameters(const FrameSetup& f) {
    return {{"mu", Shape::scalar, f.body.mu, "m^3/s^2",
             "Gravitational parameter of the field the coefficients belong to"},
            {"radius", Shape::scalar, f.body.ellipsoid.a, "m",
             "Reference radius of the field the coefficients belong to"}};
}

void require_tides(const FrameSetup& f, const std::string& where, const std::string& what) {
    if (f.flat() || !f.body.earth()) {
        throw ConfigError(where,
                          what + " are those of the Earth, and the central body is " + f.body.name);
    }
    if (!f.epoch) {
        throw ConfigError(where, what + " need the date: set run.epoch");
    }
    if (!has_time_scales()) {
        throw ConfigError(where, what + " need ERFA, which this build of Flukt does not have");
    }
}

constexpr const char* mean_pole_text =
    "The pole the pole tide is counted from: the secular pole of the conventions as updated in "
    "2018, or the mean pole of 2010 (as Orekit uses)";

bool mean_pole_2010(const ModelContext& c) {
    return c.options().value("mean_pole", std::string("secular")) == "2010";
}

bool flag(const ModelContext& c, const char* key, bool fallback) {
    const json& o = c.options();
    if (!o.contains(key) || o.at(key).is_null()) {
        return fallback;
    }
    if (!o.at(key).is_boolean()) {
        throw ConfigError(c.where() + "." + key, "must be true or false");
    }
    return o.at(key).get<bool>();
}

class SolidTides final : public ModelType {
public:
    std::string type() const override { return "solid_tides"; }
    ModelRole role() const override { return ModelRole::perturbation; }
    std::string description() const override {
        return "The change of the Earth's gravity as the Sun and the Moon deform the solid Earth, "
               "and as polar motion does (the pole tide), as IERS Conventions (2010) give it.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        return tide_parameters(f);
    }
    std::vector<OptionSpec> options() const override {
        return {{"tide_system",
                 json(),
                 true,
                 {"zero_tide", "tide_free"},
                 "The tide system of the gravity field (the \"tide_system\" of its ICGEM file): a "
                 "zero-tide field already holds the permanent tide, which is then left out here"},
                {"pole_tide",
                 true,
                 false,
                 {},
                 "Add the solid Earth pole tide (needs Earth orientation data with polar motion)"},
                {"mean_pole", "secular", false, {"secular", "2010"}, mean_pole_text},
                {"interval",
                 3600.0,
                 false,
                 {},
                 "Seconds between the points of the Sun's and the Moon's ephemeris that are "
                 "interpolated"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Acceleration from the solid Earth tides, integration frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_tides(f, where, "solid Earth tides");
        if (!f.ephemeris) {
            throw ConfigError(where,
                              "solid Earth tides need the positions of the Sun and the Moon");
        }
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& o = c.options();
        const bool zero_tide = o.at("tide_system").get<std::string>() == "zero_tide";
        double interval = 3600.0;
        if (o.contains("interval") && !o.at("interval").is_null()) {
            interval = o.at("interval").get<double>();
        }
        return std::make_unique<SolidTidesBlock>(c, zero_tide, flag(c, "pole_tide", true),
                                                 mean_pole_2010(c), interval);
    }
};

// ---------------------------------------------------------------------------------------------
// Ocean tides

/// The multipliers of Doodson's arguments from a Doodson number such as 145555 (145.555).
std::array<int, 6> doodson_multipliers(int number) {
    std::array<int, 6> n{};
    for (int i = 5; i >= 0; --i) {
        n[static_cast<std::size_t>(i)] = number % 10 - (i == 0 ? 0 : 5);
        number /= 10;
    }
    return n;
}

/// Speed of a wave in degrees per hour, from the speeds of Doodson's arguments.
double speed(const std::array<int, 6>& n) {
    constexpr std::array<double, 6> speeds{14.4920521, 0.5490165, 0.0410686,
                                           0.0046418,  0.0022064, 0.0000020};
    double s = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        s += n[i] * speeds[i];
    }
    return s;
}

/// The coefficients of FES2004 (the IERS file fes2004_Cnm-Snm.dat) for degrees 2 and up: for
/// each wave, its Doodson number and C+, S+, C-, S- in the order of `indices`.
struct OceanModel {
    std::vector<std::size_t> indices; ///< harmonic_index of each (n, m) kept
    std::vector<int> orders;          ///< m of each
    std::map<int, std::array<std::vector<double>, 4>> waves;
};

/// The whitespace-separated fields of a line, up to `count`.
std::size_t fields(std::string_view line, std::string_view* out, std::size_t count) {
    std::size_t found = 0, i = 0;
    while (found < count) {
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t' || line[i] == '\r')) {
            ++i;
        }
        if (i >= line.size()) {
            break;
        }
        const std::size_t start = i;
        while (i < line.size() && line[i] != ' ' && line[i] != '\t' && line[i] != '\r') {
            ++i;
        }
        out[found++] = line.substr(start, i - start);
    }
    return found;
}

/// Reads all of the text as a whole number or a floating-point number. Where the standard
/// library cannot read floating-point numbers with from_chars (macOS, WebAssembly), a stream in
/// the "C" locale reads them.
template <typename T>
bool parse(std::string_view s, T& value) {
#if !(defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L)
    if constexpr (std::is_floating_point_v<T>) {
        std::istringstream in{std::string(s)};
        in.imbue(std::locale::classic());
        in >> value;
        return !in.fail() && in.peek() == std::char_traits<char>::eof();
    } else
#endif
    {
        const auto r = std::from_chars(s.data(), s.data() + s.size(), value);
        return r.ec == std::errc{} && r.ptr == s.data() + s.size();
    }
}

OceanModel read_fes(const std::string& text, int degree, int order, const std::string& where) {
    OceanModel model;
    // Position of (n, m) in the kept coefficients, by n * (order + 1) + m.
    std::vector<int> position(static_cast<std::size_t>((degree + 1) * (order + 1)), -1);
    for (int n = 2; n <= degree; ++n) {
        for (int m = 0; m <= std::min(n, order); ++m) {
            position[static_cast<std::size_t>(n * (order + 1) + m)] =
                static_cast<int>(model.indices.size());
            model.indices.push_back(harmonic_index(n, m));
            model.orders.push_back(m);
        }
    }
    const std::string_view all(text);
    std::size_t start = 0;
    int line_number = 0;
    int highest = 0;
    while (start < all.size()) {
        std::size_t end = all.find('\n', start);
        if (end == std::string_view::npos) {
            end = all.size();
        }
        const std::string_view line = all.substr(start, end - start);
        start = end + 1;
        ++line_number;
        std::string_view f[8];
        int n = 0, m = 0;
        if (fields(line, f, 8) < 8 || !parse(f[2], n) || !parse(f[3], m)) {
            continue; // the header
        }
        highest = std::max(highest, n);
        if (n < 2 || n > degree || m > order || m > n) {
            continue;
        }
        const std::string_view doodson = f[0];
        const std::size_t dot = doodson.find('.');
        int whole = 0, part = 0;
        if (dot == std::string_view::npos || doodson.size() - dot != 4 ||
            !parse(doodson.substr(0, dot), whole) || !parse(doodson.substr(dot + 1), part)) {
            throw ConfigError(where, "line " + std::to_string(line_number) + ": '" +
                                         std::string(doodson) + "' is not a Doodson number");
        }
        double v[4] = {};
        for (int q = 0; q < 4; ++q) {
            if (!parse(f[4 + q], v[q])) {
                throw ConfigError(where, "line " + std::to_string(line_number) + ": '" +
                                             std::string(f[4 + q]) + "' is not a number");
            }
        }
        auto& w = model.waves[whole * 1000 + part];
        if (w[0].empty()) {
            for (auto& x : w) {
                x.assign(model.indices.size(), 0.0);
            }
        }
        constexpr double unit = 1.0e-11;
        const auto k =
            static_cast<std::size_t>(position[static_cast<std::size_t>(n * (order + 1) + m)]);
        for (std::size_t q = 0; q < 4; ++q) {
            w[q][k] = v[q] * unit;
        }
    }
    if (model.waves.empty()) {
        throw ConfigError(where, "not an ocean tide model in the format of the IERS file "
                                 "fes2004_Cnm-Snm.dat");
    }
    if (degree > highest) {
        throw ConfigError(where,
                          "the model has coefficients up to degree " + std::to_string(highest));
    }
    return model;
}

/// A wave as it is summed: its multipliers, and (C+ + C-), (S+ + S-), (S+ - S-), (C+ - C-) by
/// coefficient, so that dC = a cos + b sin and dS = c cos - d sin (equation 6.15).
struct Wave {
    std::array<int, 6> doodson;
    double rate; ///< rad/s
    std::vector<double> a, b, c, d;
};

Wave make_wave(int number, const std::array<std::vector<double>, 4>& w,
               const std::vector<int>& orders, double scale) {
    const std::array<int, 6> n = doodson_multipliers(number);
    Wave out{n, speed(n) * pi / (180.0 * 3600.0), {}, {}, {}, {}};
    const std::size_t k = orders.size();
    out.a.resize(k);
    out.b.resize(k);
    out.c.resize(k);
    out.d.resize(k);
    for (std::size_t i = 0; i < k; ++i) {
        out.a[i] = scale * (w[0][i] + w[2][i]);
        out.b[i] = scale * (w[1][i] + w[3][i]);
        // The zonal S are zero: FES2004 doubles C+ and S+ of zonal terms instead.
        out.c[i] = orders[i] == 0 ? 0.0 : scale * (w[1][i] - w[3][i]);
        out.d[i] = orders[i] == 0 ? 0.0 : scale * (w[0][i] - w[2][i]);
    }
    return out;
}

/// The doubles kept per run by the ocean tides: a flag and the index of the first node, then
/// for two nodes the changes of C and S and their rates.
std::size_t ocean_memory(std::size_t coefficients) {
    return 2 + 8 * coefficients;
}

class OceanTidesBlock final : public TideBlock {
public:
    OceanTidesBlock(const ModelContext& c, int degree, int order, std::vector<Wave> waves,
                    std::vector<std::size_t> indices, bool pole_tide, bool mean_pole_2010,
                    double interval)
        : TideBlock(c, degree, order, static_cast<int>(ocean_memory(indices.size()))),
          waves_(std::move(waves)), indices_(std::move(indices)),
          pole_tide_(pole_tide && degree >= 2 && order >= 1 &&
                     c.frames().orientation->has_polar_motion()),
          mean_pole_2010_(mean_pole_2010), interval_(interval) {}

    void evaluate(EvalContext& ctx) const override {
        const double t = ctx.values[time_];
        double* m = memory(ctx).data();
        const std::size_t k = indices_.size();
        double* dc = nullptr;
        double* ds = nullptr;
        arrays(ctx, dc, ds);
        double* node0 = m + 2;
        double* node1 = node0 + 4 * k;
        if (interval_ <= 0.0) {
            // Exactly at every evaluation.
            node(t, node0, false);
            for (std::size_t i = 0; i < k; ++i) {
                dc[indices_[i]] = node0[i];
                ds[indices_[i]] = node0[k + i];
            }
        } else {
            // Exactly at nodes `interval` apart, between them by cubic Hermite interpolation
            // with the exact rates. The nodes are kept from one evaluation to the next.
            const double h = interval_;
            const double index = std::floor(t / h);
            if (!(m[0] == 1.0 && m[1] == index)) {
                if (m[0] == 1.0 && m[1] + 1.0 == index) {
                    std::copy(node1, node1 + 4 * k, node0);
                } else {
                    node(index * h, node0, true);
                }
                node((index + 1.0) * h, node1, true);
                m[0] = 1.0;
                m[1] = index;
            }
            const double x = t / h - index;
            const double h00 = (2.0 * x - 3.0) * x * x + 1.0, h10 = ((x - 2.0) * x + 1.0) * x;
            const double h01 = (3.0 - 2.0 * x) * x * x, h11 = (x - 1.0) * x * x;
            for (std::size_t i = 0; i < k; ++i) {
                dc[indices_[i]] = h00 * node0[i] + h10 * h * node0[2 * k + i] + h01 * node1[i] +
                                  h11 * h * node1[2 * k + i];
                ds[indices_[i]] = h00 * node0[k + i] + h10 * h * node0[3 * k + i] +
                                  h01 * node1[k + i] + h11 * h * node1[3 * k + i];
            }
        }
        // The ocean pole tide, equation (6.24).
        if (pole_tide_) {
            JulianDate tt, ut1;
            dates(t, tt, ut1);
            double m1 = 0.0, m2 = 0.0;
            wobble(orientation_->data_at(t), tt, mean_pole_2010_, m1, m2);
            dc[harmonic_index(2, 1)] += -2.1778e-10 * (m1 - 0.01724 * m2);
            ds[harmonic_index(2, 1)] += -1.7232e-10 * (m2 - 0.03365 * m1);
        }
        finish(ctx, dc, ds);
    }

private:
    /// The changes of C and S at time t (equation 6.15), and with `rates` their rates, into
    /// out[0..k), out[k..2k), out[2k..3k), out[3k..4k).
    void node(double t, double* out, bool rates) const noexcept {
        const std::size_t k = indices_.size();
        std::fill(out, out + (rates ? 4 : 2) * k, 0.0);
        JulianDate tt, ut1;
        dates(t, tt, ut1);
        const std::array<double, 6> beta = doodson_arguments(tt, ut1);
        for (const Wave& w : waves_) {
            const double theta = argument(w.doodson, beta);
            const double cs = std::cos(theta), sn = std::sin(theta);
            for (std::size_t i = 0; i < k; ++i) {
                out[i] += w.a[i] * cs + w.b[i] * sn;
                out[k + i] += w.c[i] * cs - w.d[i] * sn;
            }
            if (rates) {
                const double r = w.rate;
                for (std::size_t i = 0; i < k; ++i) {
                    out[2 * k + i] += r * (w.b[i] * cs - w.a[i] * sn);
                    out[3 * k + i] += r * (-w.c[i] * sn - w.d[i] * cs);
                }
            }
        }
    }

    std::vector<Wave> waves_;
    std::vector<std::size_t> indices_;
    bool pole_tide_, mean_pole_2010_;
    double interval_;
};

class OceanTides final : public ModelType {
public:
    std::string type() const override { return "ocean_tides"; }
    ModelRole role() const override { return ModelRole::perturbation; }
    std::string description() const override {
        return "The change of the Earth's gravity as the ocean tides move water, from the "
               "FES2004 model as IERS Conventions (2010) give it, and the ocean pole tide.";
    }
    std::vector<ParamSpec> parameters(const FrameSetup& f) const override {
        return tide_parameters(f);
    }
    std::vector<OptionSpec> options() const override {
        return {{"coefficients",
                 "fes2004_Cnm-Snm.dat",
                 false,
                 {},
                 "The IERS file of FES2004's coefficients (\"flukt download fes2004\")"},
                {"degree", 30, false, {}, "Highest degree used (FES2004 goes to 100)"},
                {"order", json(), false, {}, "Highest order used (default: the degree)"},
                {"secondary_waves",
                 true,
                 false,
                 {},
                 "Add the smaller waves interpolated from the main ones (Table 6.7 of the "
                 "conventions)"},
                {"pole_tide",
                 true,
                 false,
                 {},
                 "Add the ocean pole tide (needs Earth orientation data with polar motion)"},
                {"mean_pole", "secular", false, {"secular", "2010"}, mean_pole_text},
                {"interval",
                 600.0,
                 false,
                 {},
                 "Seconds between the moments where the tides are computed exactly; between them "
                 "they are interpolated (0: exactly at every evaluation)"}};
    }
    std::vector<OutputSpec> outputs() const override {
        return {{"acceleration", Shape::vec3, "m/s^2",
                 "Acceleration from the ocean tides, integration frame"}};
    }
    void check(const FrameSetup& f, const std::string& where) const override {
        require_tides(f, where, "ocean tides");
    }
    std::unique_ptr<Block> create(const ModelContext& c) const override {
        const json& o = c.options();
        auto integer = [&](const char* key, int fallback) {
            if (!o.contains(key) || o.at(key).is_null()) {
                return fallback;
            }
            if (!o.at(key).is_number_integer() || o.at(key).get<int>() < 2) {
                throw ConfigError(c.where() + "." + key, "expected a whole number of at least 2");
            }
            return o.at(key).get<int>();
        };
        const int degree = integer("degree", 30);
        const int order = integer("order", degree);
        if (order > degree) {
            throw ConfigError(c.where() + ".order", "cannot exceed the degree");
        }
        const std::string file = o.value("coefficients", std::string("fes2004_Cnm-Snm.dat"));
        std::string text;
        try {
            text = c.read_file(file);
        } catch (const ConfigError& e) {
            throw ConfigError(c.where() + ".coefficients",
                              e.message() + ". FES2004 can be fetched with \"flukt download "
                                            "fes2004\"");
        }
        const OceanModel model = read_fes(text, degree, order, c.where() + ".coefficients");
        std::vector<Wave> waves;
        for (const auto& [number, w] : model.waves) {
            waves.push_back(make_wave(number, w, model.orders, 1.0));
        }
        if (flag(c, "secondary_waves", true)) {
            add_secondary_waves(model, waves);
        }
        double interval = 600.0;
        if (o.contains("interval") && !o.at("interval").is_null()) {
            interval = o.at("interval").get<double>();
            if (!(interval >= 0.0)) {
                throw ConfigError(c.where() + ".interval", "must be 0 or more");
            }
        }
        return std::make_unique<OceanTidesBlock>(c, degree, order, std::move(waves), model.indices,
                                                 flag(c, "pole_tide", true), mean_pole_2010(c),
                                                 interval);
    }

private:
    /// The secondary waves of Table 6.7 that the model lacks, interpolated linearly in
    /// admittance between their two pivot waves (equation 6.16).
    static void add_secondary_waves(const OceanModel& model, std::vector<Wave>& waves) {
        std::map<int, double> amplitude; // H of each wave of the table, by Doodson number
        auto number_of = [](const std::array<int, 6>& n) {
            int number = n[0];
            for (std::size_t i = 1; i < 6; ++i) {
                number = number * 10 + n[i] + 5;
            }
            return number;
        };
        for (const tides::AstronomicalWave& w : tides::astronomical_waves) {
            amplitude[number_of(w.doodson)] = w.h;
        }
        for (const tides::AstronomicalWave& w : tides::astronomical_waves) {
            if (w.pivot1 == 0) {
                continue;
            }
            const int number = number_of(w.doodson);
            if (model.waves.contains(number)) {
                continue;
            }
            // Two pivots in the table are not waves of FES2004 and differ by one digit from
            // the main waves next to them, Q1 and 2N2; they are read as those.
            auto pivot = [](int p) {
                return p == 135455 ? 135655 : p == 237755 ? 235755 : p;
            };
            const int p1 = pivot(w.pivot1), p2 = pivot(w.pivot2);
            const auto w1 = model.waves.find(p1), w2 = model.waves.find(p2);
            if (w1 == model.waves.end() || w2 == model.waves.end()) {
                continue;
            }
            const double s = speed(w.doodson), s1 = speed(doodson_multipliers(p1)),
                         s2 = speed(doodson_multipliers(p2));
            const double f2 = (s - s1) / (s2 - s1) * w.h / amplitude.at(p2);
            const double f1 = (s2 - s) / (s2 - s1) * w.h / amplitude.at(p1);
            std::array<std::vector<double>, 4> combined;
            for (std::size_t q = 0; q < 4; ++q) {
                combined[q].resize(model.indices.size());
                for (std::size_t i = 0; i < model.indices.size(); ++i) {
                    combined[q][i] = f2 * w2->second[q][i] + f1 * w1->second[q][i];
                }
            }
            waves.push_back(make_wave(number, combined, model.orders, 1.0));
        }
    }
};

} // namespace

void register_tide_models(ModelRegistry& r) {
    r.add(std::make_shared<SolidTides>());
    r.add(std::make_shared<OceanTides>());
}

} // namespace flukt
