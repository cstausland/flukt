#include <flukt/frames/earth.hpp>
#include <flukt/models/physics.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace flukt {

namespace {

struct Layer {
    double base;  ///< geopotential altitude, m
    double temp;  ///< K
    double lapse; ///< K/m
    double pressure;
};

// Layer base pressures follow from integrating the hydrostatic equation from 101325 Pa.
std::array<Layer, 8> make_layers() {
    std::array<Layer, 8> l{{
        {0.0, 288.15, -0.0065, 101325.0},
        {11000.0, 0.0, 0.0, 0.0},
        {20000.0, 0.0, 0.001, 0.0},
        {32000.0, 0.0, 0.0028, 0.0},
        {47000.0, 0.0, 0.0, 0.0},
        {51000.0, 0.0, -0.0028, 0.0},
        {71000.0, 0.0, -0.002, 0.0},
        {84852.0, 0.0, 0.0, 0.0},
    }};
    const double g_over_r = standard_gravity / us1976_gas_constant;
    for (std::size_t i = 1; i < l.size(); ++i) {
        const Layer& prev = l[i - 1];
        const double dh = l[i].base - prev.base;
        l[i].temp = prev.temp + prev.lapse * dh;
        if (prev.lapse == 0.0) {
            l[i].pressure = prev.pressure * std::exp(-g_over_r * dh / prev.temp);
        } else {
            l[i].pressure = prev.pressure * std::pow(l[i].temp / prev.temp, -g_over_r / prev.lapse);
        }
    }
    return l;
}

const std::array<Layer, 8> layers = make_layers();

/// The layer of a geopotential altitude (the first layer below zero).
std::size_t layer_of(double h) noexcept {
    std::size_t i = 0;
    while (i + 1 < layers.size() && h >= layers[i + 1].base) {
        ++i;
    }
    return i;
}

/// The standard's molecular-scale temperature and pressure at a geopotential altitude.
void standard_at(double h, double& temperature, double& pressure) noexcept {
    const Layer& l = layers[layer_of(h)];
    const double dh = h - l.base;
    const double g_over_r = standard_gravity / us1976_gas_constant;
    temperature = l.temp + l.lapse * dh;
    pressure = l.lapse == 0.0 ? l.pressure * std::exp(-g_over_r * dh / l.temp)
                              : l.pressure * std::pow(temperature / l.temp, -g_over_r / l.lapse);
}

// The temperature offset fades out between these geopotential altitudes.
constexpr double offset_full = 71000.0;
constexpr double offset_none = 84852.0;

/// The fraction of the offset at a pressure altitude.
double offset_share(double h) noexcept {
    if (h <= offset_full) {
        return 1.0;
    }
    if (h >= offset_none) {
        return 0.0;
    }
    return (offset_none - h) / (offset_none - offset_full);
}

/// The integral of offset_share(h) / T(h) from the base of a layer to h within it, for the
/// standard's linear temperature T(h) = Tb + L (h - base).
double share_integral(const Layer& l, double h) noexcept {
    const double u = h - l.base;
    const double t = l.temp + l.lapse * u;
    // Within the fading layer, share(h) = 1 - (h - offset_full) / D, linear in u.
    const bool fading = l.base == offset_full;
    const double d = offset_none - offset_full;
    if (l.lapse == 0.0) {
        return fading ? (u - u * u / (2.0 * d)) / l.temp : u / l.temp;
    }
    const double log_ratio = std::log(t / l.temp);
    double out = log_ratio / l.lapse;
    if (fading) {
        // Integral of u / (Tb + L u) du = u / L - (Tb / L^2) log(T / Tb).
        out -= (u / l.lapse - l.temp / (l.lapse * l.lapse) * log_ratio) / d;
    }
    return out;
}

/// The geopotential height of the pressure level h above the level of 101325 Pa, with the
/// offset dt: the integral of 1 + dt share(h) / T(h).
double offset_height(double h, double dt) noexcept {
    const double top = std::min(h, offset_none);
    double sum = 0.0;
    if (top >= 0.0) {
        for (std::size_t i = 0; i < layers.size() && layers[i].base < top; ++i) {
            const double end = i + 1 < layers.size() ? std::min(top, layers[i + 1].base) : top;
            sum += share_integral(layers[i], end);
        }
    } else {
        sum = share_integral(layers[0], top); // below zero, the first layer continued
    }
    return h + dt * sum;
}

} // namespace

// ---------------------------------------------------------------------------------------------
// The US Standard Atmosphere 1976 from 86 to 1000 km (NOAA-S/T 76-1562, section 1.3): the number
// densities of N2, O, O2, Ar, He and H from the diffusion equation with eddy and molecular
// diffusion, thermal diffusion and vertical flux, integrated with Simpson's rule in steps of
// 10 m as the standard's tables were made (the same scheme as in Pietrobon's public-domain
// implementation, distributed by PDAS).

namespace us76 {

constexpr int gases = 6; // N2, O, O2, Ar, He, H
constexpr double k_boltzmann = 1.380622e-23;  // J/K
constexpr double avogadro = 6.022169e26;      // 1/kmol
constexpr double r_star = 8314.32;            // J/(kmol K)
constexpr double m0 = 28.9644;                // kg/kmol
constexpr double g0 = 9.80665;                // m/s^2
constexpr double r0 = 6356766.0;              // m
constexpr double t_ice = 273.15;              // K
constexpr std::array<double, gases> molar_mass{28.0134, 15.9994, 31.9988, 39.948, 4.0026, 1.00797};
constexpr double z7 = 86000.0, z_mixed = 100000.0, z_eddy = 115000.0, z_h = 150000.0;
constexpr double z11 = 500000.0, z12 = 1000000.0;
constexpr double t7 = 186.8673, t11 = 999.2356;
// Number densities at 86 km (H: at 500 km), 1/m^3.
constexpr std::array<double, gases> n_start{1.129794e20, 8.6e16,   3.030898e19,
                                            1.3514e18,   7.58173e14, 8.0e10};
constexpr std::array<double, gases> thermal_diffusion{0.0, 0.0, 0.0, 0.0, -0.40, -0.25};
constexpr double h_flux = 7.2e11;              // 1/(m^2 s), vertical flux of H
constexpr double tau_500 = 0.40463343;         // the tau integral to 500 km
constexpr double h_integral = 9.8776951e10;    // 1/m^3
constexpr double step = 10.0;                  // m
constexpr double epsilon = 0.1;                // m

double gravity(double z) {
    return g0 * (r0 / (r0 + z)) * (r0 / (r0 + z));
}

/// Kinetic temperature (K) and its gradient (K/m) at geometric height z.
void temperature(double z, double& t, double& dt) {
    if (z < 91000.0 - epsilon) {
        t = t7;
        dt = 0.0;
    } else if (z < 110000.0 - epsilon) {
        constexpr double tc = 263.1905, a = -76.3232, b = 19942.9;
        const double x = (z - 91000.0) / b;
        const double s = std::sqrt(1.0 - x * x);
        t = tc + a * s;
        dt = -a * x / (b * s);
    } else if (z < 120000.0 - epsilon) {
        t = 240.0 + 0.012 * (z - 110000.0);
        dt = 0.012;
    } else {
        constexpr double t_inf = 1000.0, t10 = 360.0, lambda = 1.875e-5;
        const double ratio = (r0 + 120000.0) / (r0 + z);
        const double e = (t_inf - t10) * std::exp(-lambda * (z - 120000.0) * ratio);
        t = t_inf - e;
        dt = lambda * ratio * ratio * e;
    }
}

/// Eddy diffusion coefficient, m^2/s.
double eddy(double z) {
    constexpr double k7 = 120.0, ze = 95000.0, a = 4.0e8;
    if (z < ze) {
        return k7;
    }
    if (z < z_eddy - epsilon) {
        return k7 * std::exp(1.0 - a / (a - (z - ze) * (z - ze)));
    }
    return 0.0;
}

/// Vertical flux term nu_i / (D_i + K) of O, O2, Ar and He (indices 1 to 4), 1/m.
double flux(double z, int gas) {
    constexpr std::array<double, gases> q{0.0, -5.809644e-13, 1.366212e-13, 9.434079e-14,
                                          -2.457369e-13, 0.0};
    constexpr std::array<double, gases> u{0.0, 56903.11, 86000.0, 86000.0, 86000.0, 0.0};
    constexpr std::array<double, gases> w{0.0, 2.706240e-14, 8.333333e-14, 8.333333e-14,
                                          6.666667e-13, 0.0};
    const auto g = static_cast<std::size_t>(gas);
    double d = z - u[g];
    double x = q[g] * d * d * std::exp(-w[g] * d * d * d);
    if (gas == 1 && z < 97000.0) {
        d = 97000.0 - z;
        x += -3.416248e-12 * d * d * std::exp(-5.008765e-13 * d * d * d);
    }
    return x;
}

/// Mean molar mass of the gases a species diffuses through, and its molecular diffusion
/// coefficient (m^2/s).
void diffusion(double z, double t, int gas, const std::array<double, gases>& n, double& m,
               double& d) {
    constexpr std::array<double, gases> a{0.0, 6.986e20, 4.863e20, 4.487e20, 1.700e21, 3.305e21};
    constexpr std::array<double, gases> b{0.0, 0.750, 0.750, 0.870, 0.691, 0.500};
    // O and O2 diffuse through N2; Ar and He through N2, O and O2; H through all but H.
    const int last = gas <= 2 ? 0 : (gas <= 4 ? 2 : 4);
    double sum = 0.0, weighted = 0.0;
    for (int k = 0; k <= last; ++k) {
        const auto uk = static_cast<std::size_t>(k);
        sum += n[uk];
        weighted += n[uk] * molar_mass[uk];
    }
    m = z < z_mixed - epsilon ? m0 : weighted / sum;
    const auto g = static_cast<std::size_t>(gas);
    d = a[g] * std::pow(t / t_ice, b[g]) / sum;
}

/// The table: logarithms of density and pressure, and the ratio of specific heats, every 100 m
/// from 86 to 1000 km.
struct UpperTable {
    static constexpr double spacing = 100.0;
    std::vector<double> log_density, log_pressure, gamma;
};

UpperTable compute_upper() {
    UpperTable out;
    std::array<double, gases> n = n_start;
    n[5] = 0.0;
    std::array<double, gases> integral{};
    std::array<double, gases> f_previous{};
    // The tau integral of hydrogen, by the trapezoidal rule in half steps.
    double tau_last = 0.0, tau_integral = 0.0;
    auto f_of = [&](double z, double t, double dt, int gas) {
        const double g = gravity(z);
        if (gas == 0) {
            const double m = z < z_mixed - epsilon ? m0 : molar_mass[0];
            return m * g / (r_star * t);
        }
        const auto ug = static_cast<std::size_t>(gas);
        if (gas < 5) {
            double f = 0.0;
            if (z < z_eddy - epsilon) {
                double m = 0.0, d = 0.0;
                diffusion(z, t, gas, n, m, d);
                const double k = eddy(z);
                f = d * (molar_mass[ug] + m * k / d + thermal_diffusion[ug] * r_star * dt / g) /
                    (d + k);
            } else {
                f = molar_mass[ug] + thermal_diffusion[ug] * r_star * dt / g;
            }
            return g * f / (r_star * t) + flux(z, gas);
        }
        // Hydrogen.
        if (z < z_h - epsilon) {
            return 0.0;
        }
        const double tau = g / t * (molar_mass[5] / r_star);
        if (z < z_h + epsilon) {
            tau_last = tau;
            tau_integral = 0.0;
            return 0.0;
        }
        tau_integral += step * (tau_last + tau) / 4.0;
        tau_last = tau;
        if (z >= z11 - epsilon) {
            return 0.0;
        }
        double m = 0.0, d = 0.0;
        diffusion(z, t, 5, n, m, d);
        return h_flux * std::exp((1.0 + thermal_diffusion[5]) * std::log(t / t11) + tau_integral -
                                 tau_500) /
               d;
    };
    auto store = [&](double t) {
        // N2 and O2 have two degrees of freedom of rotation besides the three of translation;
        // the others are atoms.
        constexpr std::array<double, gases> heat{2.5, 1.5, 2.5, 1.5, 1.5, 1.5}; // c_v / R
        double sum = 0.0, mass = 0.0, cv = 0.0;
        for (std::size_t k = 0; k < gases; ++k) {
            sum += n[k];
            mass += n[k] * molar_mass[k];
            cv += n[k] * heat[k];
        }
        out.log_pressure.push_back(std::log(sum * k_boltzmann * t));
        out.log_density.push_back(std::log(mass / avogadro));
        out.gamma.push_back(1.0 + sum / cv);
    };
    {
        double t = 0.0, dt = 0.0;
        temperature(z7, t, dt);
        for (int gas = 0; gas < gases; ++gas) {
            f_previous[static_cast<std::size_t>(gas)] = f_of(z7, t, dt, gas);
        }
        store(t);
    }
    const int steps = static_cast<int>(std::lround((z12 - z7) / step));
    for (int i = 1; i <= steps; ++i) {
        const double z_half = z7 + (i - 0.5) * step;
        const double z = z7 + i * step;
        double t_half = 0.0, dt_half = 0.0, t = 0.0, dt = 0.0;
        temperature(z_half, t_half, dt_half);
        temperature(z, t, dt);
        for (int gas = 0; gas < gases; ++gas) {
            const auto ug = static_cast<std::size_t>(gas);
            const double f_half = f_of(z_half, t_half, dt_half, gas);
            const double f_end = f_of(z, t, dt, gas);
            integral[ug] += step * (f_previous[ug] + 4.0 * f_half + f_end) / 6.0;
            f_previous[ug] = f_end;
            if (gas < 5) {
                n[ug] = n_start[ug] * t7 * std::exp(-integral[ug]) / t;
            } else if (z < z_h - epsilon) {
                n[5] = 0.0;
            } else {
                n[5] = (n_start[5] + h_integral - integral[5]) *
                       std::exp((1.0 + thermal_diffusion[5]) * std::log(t11 / t) + tau_500 -
                                tau_integral);
            }
        }
        if (i % 10 == 0) {
            store(t);
        }
    }
    return out;
}

const UpperTable& upper_table() {
    static const UpperTable table = compute_upper();
    return table;
}

/// Heights (m) where the profile has corners; interpolation does not reach across them.
constexpr std::array<double, 7> corners{91000.0, 100000.0, 110000.0, 115000.0,
                                         120000.0, 150000.0, 500000.0};

/// Cubic interpolation of a table at z, through four points that do not reach across a corner.
double interpolate(const std::vector<double>& v, double z) {
    const double x = (z - z7) / UpperTable::spacing;
    const int last = static_cast<int>(v.size()) - 1;
    int k = std::clamp(static_cast<int>(std::floor(x)), 0, last - 1);
    // The smooth stretch around [k, k+1].
    int lo = 0, hi = last;
    for (double c : corners) {
        const int ci = static_cast<int>(std::lround((c - z7) / UpperTable::spacing));
        if (ci <= k) {
            lo = std::max(lo, ci);
        } else {
            hi = std::min(hi, ci);
            break;
        }
    }
    int i0 = std::clamp(k - 1, lo, std::max(lo, hi - 3));
    const double* p = v.data() + i0;
    const double s = x - i0;
    // Lagrange polynomial through the points i0 .. i0 + 3.
    return p[0] * (s - 1) * (s - 2) * (s - 3) / -6.0 + p[1] * s * (s - 2) * (s - 3) / 2.0 +
           p[2] * s * (s - 1) * (s - 3) / -2.0 + p[3] * s * (s - 1) * (s - 2) / 6.0;
}

/// Kinetic over molecular-scale temperature (M / M0) from 80 to 86 km, in steps of 0.5 km.
double molar_mass_ratio(double z) {
    constexpr std::array<double, 13> f{1.000000, 0.999996, 0.999989, 0.999971, 0.999941,
                                       0.999909, 0.999870, 0.999829, 0.999786, 0.999741,
                                       0.999694, 0.999641, 0.999579};
    if (z < 80000.0) {
        return 1.0;
    }
    const double x = std::min((z - 80000.0) / 500.0, 12.0);
    const int i = std::min(static_cast<int>(x), 11);
    return f[static_cast<std::size_t>(i)] +
           (f[static_cast<std::size_t>(i) + 1] - f[static_cast<std::size_t>(i)]) * (x - i);
}

} // namespace us76

AtmosphereState us1976(double altitude) noexcept {
    if (altitude > us76::z7) {
        const us76::UpperTable& table = us76::upper_table();
        AtmosphereState s;
        double dt = 0.0;
        double gamma = table.gamma.back();
        if (altitude <= us76::z12) {
            s.density = std::exp(us76::interpolate(table.log_density, altitude));
            s.pressure = std::exp(us76::interpolate(table.log_pressure, altitude));
            gamma = us76::interpolate(table.gamma, altitude);
            us76::temperature(altitude, s.temperature, dt);
        } else {
            // Beyond the standard: falling as over its last 100 m.
            const std::size_t last = table.log_density.size() - 1;
            const double dz = (altitude - us76::z12) / us76::UpperTable::spacing;
            s.density = std::exp(table.log_density[last] +
                                 dz * (table.log_density[last] - table.log_density[last - 1]));
            s.pressure = std::exp(table.log_pressure[last] +
                                  dz * (table.log_pressure[last] - table.log_pressure[last - 1]));
            us76::temperature(us76::z12, s.temperature, dt);
        }
        s.speed_of_sound = std::sqrt(gamma * s.pressure / s.density);
        return s;
    }
    const double h = us1976_earth_radius * altitude / (us1976_earth_radius + altitude);
    std::size_t i = 0;
    while (i + 1 < layers.size() && h >= layers[i + 1].base) {
        ++i;
    }
    const Layer& l = layers[i];
    const double dh = h - l.base;
    const double g_over_r = standard_gravity / us1976_gas_constant;
    AtmosphereState s;
    s.temperature = l.temp + l.lapse * dh;
    if (l.lapse == 0.0) {
        s.pressure = l.pressure * std::exp(-g_over_r * dh / l.temp);
    } else {
        s.pressure = l.pressure * std::pow(s.temperature / l.temp, -g_over_r / l.lapse);
    }
    s.density = s.pressure / (us1976_gas_constant * s.temperature);
    s.speed_of_sound = std::sqrt(us1976_gamma * us1976_gas_constant * s.temperature);
    // The layers give the molecular-scale temperature; the kinetic temperature is lower by the
    // ratio of molar masses from 80 km up.
    s.temperature *= us76::molar_mass_ratio(altitude);
    return s;
}

double us1976_pressure_altitude(double pressure) noexcept {
    const double g_over_r = standard_gravity / us1976_gas_constant;
    std::size_t i = 0;
    while (i + 1 < layers.size() && pressure <= layers[i + 1].pressure) {
        ++i;
    }
    const Layer& l = layers[i];
    if (l.lapse == 0.0) {
        return l.base - l.temp / g_over_r * std::log(pressure / l.pressure);
    }
    return l.base + l.temp / l.lapse * (std::pow(pressure / l.pressure, -l.lapse / g_over_r) - 1.0);
}

AtmosphereState us1976(double altitude, double temperature_offset,
                       double sea_level_pressure) noexcept {
    if (temperature_offset == 0.0 && sea_level_pressure == us1976_sea_level_pressure) {
        return us1976(altitude);
    }
    const double dt = temperature_offset;
    const double r0 = us1976_earth_radius;
    // The pressure altitude of the ground, and the geopotential height of the vehicle above it.
    const double h0 = us1976_pressure_altitude(sea_level_pressure);
    const double g0 = offset_height(h0, dt);
    const double z = r0 * altitude / (r0 + altitude);
    // Above the fading layer: the standard's upper atmosphere, shifted.
    const double z_top = offset_height(offset_none, dt) - g0;
    if (z >= z_top) {
        const double shift = r0 * z_top / (r0 - z_top) - r0 * offset_none / (r0 - offset_none);
        return us1976(altitude - shift);
    }
    // The pressure altitude h of the vehicle: offset_height(h) - g0 = z, by Newton's method
    // (the derivative 1 + dt share / T is the ratio of the temperatures, near 1).
    double h = z + h0;
    for (int i = 0; i < 50; ++i) {
        double t = 0.0, p = 0.0;
        standard_at(h, t, p);
        const double step = (offset_height(h, dt) - g0 - z) / (1.0 + dt * offset_share(h) / t);
        h -= step;
        if (!(std::abs(step) > 1e-9 * (1.0 + std::abs(h)))) {
            break;
        }
    }
    double t = 0.0, p = 0.0;
    standard_at(h, t, p);
    AtmosphereState s;
    const double tm = t + dt * offset_share(h); // molecular-scale temperature
    s.pressure = p;
    s.density = p / (us1976_gas_constant * tm);
    s.speed_of_sound = std::sqrt(us1976_gamma * us1976_gas_constant * tm);
    // Kinetic temperature: lower by the ratio of molar masses from 80 km up, at the geometric
    // height the pressure level has in the standard.
    s.temperature = tm * us76::molar_mass_ratio(r0 * h / (r0 - h));
    return s;
}

namespace {

/// Total over static pressure behind a pitot tube's normal shock (Rayleigh), gamma = 1.4, for
/// Mach numbers of 1 and more: (1.2 M^2)^3.5 (6 / (7 M^2 - 1))^2.5.
double rayleigh_pitot_ratio(double mach) noexcept {
    const double m2 = mach * mach;
    return std::pow(1.2 * m2, 3.5) * std::pow(6.0 / (7.0 * m2 - 1.0), 2.5);
}

} // namespace

double impact_pressure(double mach, double pressure) noexcept {
    const double m = std::abs(mach);
    if (m < 1.0) {
        return pressure * (std::pow(1.0 + 0.2 * m * m, 3.5) - 1.0);
    }
    return pressure * (rayleigh_pitot_ratio(m) - 1.0);
}

double calibrated_airspeed(double mach, double pressure) noexcept {
    const double a0 = std::sqrt(us1976_gamma * us1976_gas_constant * us1976_sea_level_temperature);
    const double ratio = impact_pressure(mach, pressure) / us1976_sea_level_pressure + 1.0;
    // The subsonic relation, exact up to the speed of sound at sea level.
    double m = std::sqrt(std::max(0.0, 5.0 * (std::pow(ratio, 2.0 / 7.0) - 1.0)));
    if (m > 1.0) {
        // Above it, the Rayleigh relation, solved by Newton's method on its logarithm.
        const double target = std::log(ratio);
        for (int i = 0; i < 50; ++i) {
            const double m2 = m * m;
            const double f = std::log(rayleigh_pitot_ratio(m)) - target;
            const double df = 7.0 / m - 35.0 * m / (7.0 * m2 - 1.0);
            const double step = f / df;
            m -= step;
            if (std::abs(step) < 1e-15 * m) {
                break;
            }
        }
    }
    return a0 * m;
}

Vec3 gravity_j2(const Vec3& r, double mu, double j2, double radius) noexcept {
    const double r2 = norm2(r);
    const double rn = std::sqrt(r2);
    const double z2_r2 = r.z * r.z / r2;
    const double k = 1.5 * j2 * radius * radius / r2;
    const double s = -mu / (r2 * rn);
    const double common = 1.0 - k * (5.0 * z2_r2 - 1.0);
    return {s * r.x * common, s * r.y * common, s * r.z * (1.0 - k * (5.0 * z2_r2 - 3.0))};
}

Vec3 gravity_j2(const Vec3& r, double mu, double j2, double radius, const Vec3& pole) noexcept {
    const double r2 = norm2(r);
    const double rn = std::sqrt(r2);
    const double z = dot(r, pole);
    const double k = 1.5 * j2 * radius * radius / r2;
    const double s = -mu / (r2 * rn);
    // -mu r / r^3 - 1.5 J2 mu R^2 / r^5 ((1 - 5 z^2 / r^2) r + 2 z pole)
    return r * (s * (1.0 + k * (1.0 - 5.0 * z * z / r2))) + pole * (2.0 * s * k * z);
}

} // namespace flukt
