// NRLMSISE-00, translated from NRL's Fortran (third_party/nrlmsise00/nrlmsise00_sub.for, a work
// of the US Government) into C++ that computes in double precision and keeps no state between
// calls. The Fortran remembers the last inputs to skip work and passes intermediate values
// between routines through common blocks; here they are passed explicitly. Where a Fortran routine
// read such a value, the comment names it. Names and the order of operations follow the Fortran,
// so that the two can be read side by side; indices of arrays stay one-based where the Fortran's
// are, through the helpers P() and plg[l][m].
//
// The switches of the model are all on (1), apart from switch 9 (magnetic activity), which is
// 1 for the daily Ap and -1 for the 3-hour history of Ap.

#include "flukt/models/nrlmsise00.hpp"

#include "nrlmsise00_data.hpp"

#include <algorithm>
#include <cmath>

namespace flukt {

namespace {

using msis::coefficients;

constexpr double dgtr = 1.74533e-2; // degrees to radians, as the model has it
constexpr double dr = 1.72142e-2;   // 2 pi / 365
constexpr double hr = 0.2618;       // 2 pi / 24 hours
constexpr double sr = 7.2722e-5;    // 2 pi / 86400 seconds
constexpr double rgas = 831.4;
constexpr double amu_grams = 1.66e-24; // the model's mass of a unit of atomic mass

/// The values the Fortran keeps in COMMON/LPOLY/ and COMMON/PARMB/, set from the inputs.
struct Context {
    double plg[10][5] = {}; // associated Legendre functions PLG(l, m) of the latitude
    double ctloc = 0.0, stloc = 0.0, c2tloc = 0.0, s2tloc = 0.0, c3tloc = 0.0, s3tloc = 0.0;
    double day = 0.0, df = 0.0, dfa = 0.0;
    double sec = 0.0, lat = 0.0, longitude = 0.0, tloc = 0.0, f107a = 0.0;
    const double* ap = nullptr;
    bool history = false;
    double gsurf = 0.0, re = 0.0;
};

/// GLOBE7's value, and the magnetic activity it computed (APDF and APT(1) of COMMON/LPOLY/),
/// which GLOB7S reads afterwards.
struct Globe {
    double value = 0.0, apdf = 0.0, apt = 0.0;
};

/// GLATF: gravity at the surface (cm/s^2) and the effective radius of the Earth (km).
void glatf(double lat, double& gv, double& reff) {
    const double c2 = std::cos(2.0 * dgtr * lat);
    gv = 980.616 * (1.0 - 0.0026373 * c2);
    reff = 2.0 * gv / (3.085462e-6 + 2.27e-9 * c2) * 1.0e-5;
}

Context make_context(const Nrlmsise00Input& in) {
    Context c;
    c.day = in.day_of_year;
    c.sec = in.seconds;
    c.lat = in.latitude;
    c.longitude = in.longitude;
    c.tloc = in.local_solar_time;
    c.f107a = in.f107a;
    c.ap = in.ap.data();
    c.history = in.ap_history;
    c.df = in.f107 - in.f107a;
    c.dfa = in.f107a - 150.0;
    // GLOBE7: Legendre functions of the latitude.
    const double cc = std::sin(in.latitude * dgtr);
    const double s = std::cos(in.latitude * dgtr);
    const double c2 = cc * cc, c4 = c2 * c2, s2 = s * s;
    auto& plg = c.plg;
    plg[2][1] = cc;
    plg[3][1] = 0.5 * (3.0 * c2 - 1.0);
    plg[4][1] = 0.5 * (5.0 * cc * c2 - 3.0 * cc);
    plg[5][1] = (35.0 * c4 - 30.0 * c2 + 3.0) / 8.0;
    plg[6][1] = (63.0 * c2 * c2 * cc - 70.0 * c2 * cc + 15.0 * cc) / 8.0;
    plg[7][1] = (11.0 * cc * plg[6][1] - 5.0 * plg[5][1]) / 6.0;
    plg[2][2] = s;
    plg[3][2] = 3.0 * cc * s;
    plg[4][2] = 1.5 * (5.0 * c2 - 1.0) * s;
    plg[5][2] = 2.5 * (7.0 * c2 * cc - 3.0 * cc) * s;
    plg[6][2] = 1.875 * (21.0 * c4 - 14.0 * c2 + 1.0) * s;
    plg[7][2] = (11.0 * cc * plg[6][2] - 6.0 * plg[5][2]) / 5.0;
    plg[3][3] = 3.0 * s2;
    plg[4][3] = 15.0 * s2 * cc;
    plg[5][3] = 7.5 * (7.0 * c2 - 1.0) * s2;
    plg[6][3] = 3.0 * cc * plg[5][3] - 2.0 * plg[4][3];
    plg[7][3] = (11.0 * cc * plg[6][3] - 7.0 * plg[5][3]) / 4.0;
    plg[8][3] = (13.0 * cc * plg[7][3] - 8.0 * plg[6][3]) / 5.0;
    plg[4][4] = 15.0 * s2 * s;
    plg[5][4] = 105.0 * s2 * s * cc;
    plg[6][4] = (9.0 * cc * plg[5][4] - 7.0 * plg[4][4]) / 2.0;
    plg[7][4] = (11.0 * cc * plg[6][4] - 8.0 * plg[5][4]) / 3.0;
    // Local time.
    c.stloc = std::sin(hr * c.tloc);
    c.ctloc = std::cos(hr * c.tloc);
    c.s2tloc = std::sin(2.0 * hr * c.tloc);
    c.c2tloc = std::cos(2.0 * hr * c.tloc);
    c.s3tloc = std::sin(3.0 * hr * c.tloc);
    c.c3tloc = std::cos(3.0 * hr * c.tloc);
    // GTD7 (latitude variation of gravity).
    glatf(in.latitude, c.gsurf, c.re);
    return c;
}

/// GLOBE7: the variations of the upper thermosphere, G(L), for the coefficients p.
Globe globe7(const Context& c, const double* p) {
    auto P = [p](int i) {
        return p[i - 1];
    };
    const auto& plg = c.plg;
    double t[15] = {};
    Globe g;
    const double cd14 = std::cos(dr * (c.day - P(14)));
    const double cd18 = std::cos(2.0 * dr * (c.day - P(18)));
    const double cd32 = std::cos(dr * (c.day - P(32)));
    const double cd39 = std::cos(2.0 * dr * (c.day - P(39)));
    const double df = c.df, dfa = c.dfa;
    // F10.7 effect.
    t[1] = P(20) * df * (1.0 + P(60) * dfa) + P(21) * df * df + P(22) * dfa + P(30) * dfa * dfa;
    const double f1 = 1.0 + (P(48) * dfa + P(20) * df + P(21) * df * df);
    const double f2 = 1.0 + (P(50) * dfa + P(20) * df + P(21) * df * df);
    // Time independent.
    t[2] = (P(2) * plg[3][1] + P(3) * plg[5][1] + P(23) * plg[7][1]) + P(15) * plg[3][1] * dfa +
           P(27) * plg[2][1];
    // Symmetrical annual and semiannual, asymmetrical annual and semiannual.
    t[3] = P(19) * cd32;
    t[4] = (P(16) + P(17) * plg[3][1]) * cd18;
    t[5] = f1 * (P(10) * plg[2][1] + P(11) * plg[4][1]) * cd14;
    t[6] = P(38) * plg[2][1] * cd39;
    // Diurnal.
    const double t71 = P(12) * plg[3][2] * cd14;
    const double t72 = P(13) * plg[3][2] * cd14;
    t[7] = f2 * ((P(4) * plg[2][2] + P(5) * plg[4][2] + P(28) * plg[6][2] + t71) * c.ctloc +
                 (P(7) * plg[2][2] + P(8) * plg[4][2] + P(29) * plg[6][2] + t72) * c.stloc);
    // Semidiurnal.
    const double t81 = (P(24) * plg[4][3] + P(36) * plg[6][3]) * cd14;
    const double t82 = (P(34) * plg[4][3] + P(37) * plg[6][3]) * cd14;
    t[8] = f2 * ((P(6) * plg[3][3] + P(42) * plg[5][3] + t81) * c.c2tloc +
                 (P(9) * plg[3][3] + P(43) * plg[5][3] + t82) * c.s2tloc);
    // Terdiurnal.
    t[14] = f2 * ((P(40) * plg[4][4] + (P(94) * plg[5][4] + P(47) * plg[7][4]) * cd14) * c.s3tloc +
                  (P(41) * plg[4][4] + (P(95) * plg[5][4] + P(49) * plg[7][4]) * cd14) * c.c3tloc);
    // Magnetic activity.
    if (!c.history) {
        const double apd = c.ap[0] - 4.0;
        double p44 = P(44);
        const double p45 = P(45);
        if (p44 < 0.0) {
            p44 = 1.0e-5;
        }
        g.apdf = apd + (p45 - 1.0) * (apd + (std::exp(-p44 * apd) - 1.0) / p44);
        t[9] = g.apdf * (P(33) + P(46) * plg[3][1] + P(35) * plg[5][1] +
                         (P(101) * plg[2][1] + P(102) * plg[4][1] + P(103) * plg[6][1]) * cd14 +
                         (P(122) * plg[2][2] + P(123) * plg[4][2] + P(124) * plg[6][2]) *
                             std::cos(hr * (c.tloc - P(125))));
    } else if (P(52) != 0.0) {
        double exp1 =
            std::exp(-10800.0 * std::abs(P(52)) / (1.0 + P(139) * (45.0 - std::abs(c.lat))));
        if (exp1 > 0.99999) {
            exp1 = 0.99999;
        }
        // The Fortran raises P(25) to 1e-4 in the coefficients themselves; it is used only here.
        const double p25 = P(25) < 1.0e-4 ? 1.0e-4 : P(25);
        const double p26 = P(26);
        auto g0 = [p25, p26](double a) {
            return a - 4.0 +
                   (p26 - 1.0) *
                       (a - 4.0 + (std::exp(-std::abs(p25) * (a - 4.0)) - 1.0) / std::abs(p25));
        };
        auto sumex = [](double ex) {
            return 1.0 + (1.0 - std::pow(ex, 19)) / (1.0 - ex) * std::pow(ex, 0.5);
        };
        const double* ap = c.ap;
        g.apt = (g0(ap[1]) +
                 (g0(ap[2]) * exp1 + g0(ap[3]) * exp1 * exp1 + g0(ap[4]) * std::pow(exp1, 3) +
                  (g0(ap[5]) * std::pow(exp1, 4) + g0(ap[6]) * std::pow(exp1, 12)) *
                      (1.0 - std::pow(exp1, 8)) / (1.0 - exp1))) /
                sumex(exp1);
        t[9] = g.apt * (P(51) + P(97) * plg[3][1] + P(55) * plg[5][1] +
                        (P(126) * plg[2][1] + P(127) * plg[4][1] + P(128) * plg[6][1]) * cd14 +
                        (P(129) * plg[2][2] + P(130) * plg[4][2] + P(131) * plg[6][2]) *
                            std::cos(hr * (c.tloc - P(132))));
    }
    // Longitudinal.
    const double lon = c.longitude;
    t[11] = (1.0 + P(81) * dfa) *
            ((P(65) * plg[3][2] + P(66) * plg[5][2] + P(67) * plg[7][2] + P(104) * plg[2][2] +
              P(105) * plg[4][2] + P(106) * plg[6][2] +
              (P(110) * plg[2][2] + P(111) * plg[4][2] + P(112) * plg[6][2]) * cd14) *
                 std::cos(dgtr * lon) +
             (P(91) * plg[3][2] + P(92) * plg[5][2] + P(93) * plg[7][2] + P(107) * plg[2][2] +
              P(108) * plg[4][2] + P(109) * plg[6][2] +
              (P(113) * plg[2][2] + P(114) * plg[4][2] + P(115) * plg[6][2]) * cd14) *
                 std::sin(dgtr * lon));
    // UT and mixed UT and longitude.
    t[12] = (1.0 + P(96) * plg[2][1]) * (1.0 + P(82) * dfa) * (1.0 + P(120) * plg[2][1] * cd14) *
            ((P(69) * plg[2][1] + P(70) * plg[4][1] + P(71) * plg[6][1]) *
             std::cos(sr * (c.sec - P(72))));
    t[12] += (P(77) * plg[4][3] + P(78) * plg[6][3] + P(79) * plg[8][3]) *
             std::cos(sr * (c.sec - P(80)) + 2.0 * dgtr * lon) * (1.0 + P(138) * dfa);
    // UT, longitude and magnetic activity.
    if (!c.history) {
        t[13] = g.apdf * (1.0 + P(121) * plg[2][1]) *
                    ((P(61) * plg[3][2] + P(62) * plg[5][2] + P(63) * plg[7][2]) *
                     std::cos(dgtr * (lon - P(64)))) +
                g.apdf * (P(116) * plg[2][2] + P(117) * plg[4][2] + P(118) * plg[6][2]) * cd14 *
                    std::cos(dgtr * (lon - P(119))) +
                g.apdf * (P(84) * plg[2][1] + P(85) * plg[4][1] + P(86) * plg[6][1]) *
                    std::cos(sr * (c.sec - P(76)));
    } else if (P(52) != 0.0) {
        t[13] = g.apt * (1.0 + P(133) * plg[2][1]) *
                    ((P(53) * plg[3][2] + P(99) * plg[5][2] + P(68) * plg[7][2]) *
                     std::cos(dgtr * (lon - P(98)))) +
                g.apt * (P(134) * plg[2][2] + P(135) * plg[4][2] + P(136) * plg[6][2]) * cd14 *
                    std::cos(dgtr * (lon - P(137))) +
                g.apt * (P(56) * plg[2][1] + P(57) * plg[4][1] + P(58) * plg[6][1]) *
                    std::cos(sr * (c.sec - P(59)));
    }
    double tinf = P(31);
    for (int i = 1; i <= 14; ++i) {
        tinf += t[i];
    }
    g.value = tinf;
    return g;
}

/// GLOB7S: the variations of the lower atmosphere for the coefficients p. `apdf` and `apt` are
/// those of the GLOBE7 computed last before it in NRL's code.
double glob7s(const Context& c, const double* p, double apdf, double apt) {
    auto P = [p](int i) {
        return p[i - 1];
    };
    const auto& plg = c.plg;
    double t[15] = {};
    const double cd32 = std::cos(dr * (c.day - P(32)));
    const double cd18 = std::cos(2.0 * dr * (c.day - P(18)));
    const double cd14 = std::cos(dr * (c.day - P(14)));
    const double cd39 = std::cos(2.0 * dr * (c.day - P(39)));
    // F10.7.
    t[1] = P(22) * c.dfa;
    // Time independent.
    t[2] = P(2) * plg[3][1] + P(3) * plg[5][1] + P(23) * plg[7][1] + P(27) * plg[2][1] +
           P(15) * plg[4][1] + P(60) * plg[6][1];
    // Symmetrical annual and semiannual, asymmetrical annual and semiannual.
    t[3] = (P(19) + P(48) * plg[3][1] + P(30) * plg[5][1]) * cd32;
    t[4] = (P(16) + P(17) * plg[3][1] + P(31) * plg[5][1]) * cd18;
    t[5] = (P(10) * plg[2][1] + P(11) * plg[4][1] + P(21) * plg[6][1]) * cd14;
    t[6] = P(38) * plg[2][1] * cd39;
    // Diurnal.
    const double t71 = P(12) * plg[3][2] * cd14;
    const double t72 = P(13) * plg[3][2] * cd14;
    t[7] = (P(4) * plg[2][2] + P(5) * plg[4][2] + t71) * c.ctloc +
           (P(7) * plg[2][2] + P(8) * plg[4][2] + t72) * c.stloc;
    // Semidiurnal.
    const double t81 = (P(24) * plg[4][3] + P(36) * plg[6][3]) * cd14;
    const double t82 = (P(34) * plg[4][3] + P(37) * plg[6][3]) * cd14;
    t[8] = (P(6) * plg[3][3] + P(42) * plg[5][3] + t81) * c.c2tloc +
           (P(9) * plg[3][3] + P(43) * plg[5][3] + t82) * c.s2tloc;
    // Terdiurnal.
    t[14] = P(40) * plg[4][4] * c.s3tloc + P(41) * plg[4][4] * c.c3tloc;
    // Magnetic activity.
    if (!c.history) {
        t[9] = apdf * (P(33) + P(46) * plg[3][1]);
    } else {
        t[9] = P(51) * apt + P(97) * plg[3][1] * apt;
    }
    // Longitudinal.
    t[11] =
        (1.0 +
         plg[2][1] * (P(81) * std::cos(dr * (c.day - P(82))) +
                      P(86) * std::cos(2.0 * dr * (c.day - P(87)))) +
         P(84) * std::cos(dr * (c.day - P(85))) + P(88) * std::cos(2.0 * dr * (c.day - P(89)))) *
        ((P(65) * plg[3][2] + P(66) * plg[5][2] + P(67) * plg[7][2] + P(75) * plg[2][2] +
          P(76) * plg[4][2] + P(77) * plg[6][2]) *
             std::cos(dgtr * c.longitude) +
         (P(91) * plg[3][2] + P(92) * plg[5][2] + P(93) * plg[7][2] + P(78) * plg[2][2] +
          P(79) * plg[4][2] + P(80) * plg[6][2]) *
             std::sin(dgtr * c.longitude));
    double tt = 0.0;
    for (int i = 1; i <= 14; ++i) {
        tt += t[i];
    }
    return tt;
}

/// SPLINE: second derivatives of a cubic spline through (x, y) with end slopes yp1 and ypn.
template <std::size_t N>
void spline(const double (&x)[N], const double (&y)[N], double yp1, double ypn, double (&y2)[N]) {
    double u[N] = {};
    y2[0] = -0.5;
    u[0] = (3.0 / (x[1] - x[0])) * ((y[1] - y[0]) / (x[1] - x[0]) - yp1);
    for (std::size_t i = 1; i + 1 < N; ++i) {
        const double sig = (x[i] - x[i - 1]) / (x[i + 1] - x[i - 1]);
        const double p = sig * y2[i - 1] + 2.0;
        y2[i] = (sig - 1.0) / p;
        u[i] =
            (6.0 * ((y[i + 1] - y[i]) / (x[i + 1] - x[i]) - (y[i] - y[i - 1]) / (x[i] - x[i - 1])) /
                 (x[i + 1] - x[i - 1]) -
             sig * u[i - 1]) /
            p;
    }
    const double qn = 0.5;
    const double un =
        (3.0 / (x[N - 1] - x[N - 2])) * (ypn - (y[N - 1] - y[N - 2]) / (x[N - 1] - x[N - 2]));
    y2[N - 1] = (un - qn * u[N - 2]) / (qn * y2[N - 2] + 1.0);
    for (std::size_t k = N - 1; k-- > 0;) {
        y2[k] = y2[k] * y2[k + 1] + u[k];
    }
}

/// SPLINT: the spline's value at x.
template <std::size_t N>
double splint(const double (&xa)[N], const double (&ya)[N], const double (&y2a)[N], double x) {
    std::size_t klo = 0, khi = N - 1;
    while (khi - klo > 1) {
        const std::size_t k = (khi + klo) / 2;
        if (xa[k] > x) {
            khi = k;
        } else {
            klo = k;
        }
    }
    const double h = xa[khi] - xa[klo];
    const double a = (xa[khi] - x) / h;
    const double b = (x - xa[klo]) / h;
    return a * ya[klo] + b * ya[khi] +
           ((a * a * a - a) * y2a[klo] + (b * b * b - b) * y2a[khi]) * h * h / 6.0;
}

/// SPLINI: the spline's integral from xa[0] to x.
template <std::size_t N>
double splini(const double (&xa)[N], const double (&ya)[N], const double (&y2a)[N], double x) {
    double yi = 0.0;
    std::size_t klo = 0, khi = 1;
    while (x > xa[klo] && khi < N) {
        double xx = x;
        if (khi < N - 1) {
            xx = std::min(x, xa[khi]);
        }
        const double h = xa[khi] - xa[klo];
        const double a = (xa[khi] - xx) / h;
        const double b = (xx - xa[klo]) / h;
        const double a2 = a * a, b2 = b * b;
        yi += ((1.0 - a2) * ya[klo] / 2.0 + b2 * ya[khi] / 2.0 +
               ((-(1.0 + a2 * a2) / 4.0 + a2 / 2.0) * y2a[klo] +
                (b2 * b2 / 4.0 - b2 / 2.0) * y2a[khi]) *
                   h * h / 6.0) *
              h;
        ++klo;
        ++khi;
    }
    return yi;
}

/// The temperature profile of the lower thermosphere (COMMON/MESO7/ TN1, TGN1).
struct Thermosphere {
    double tinf = 0.0, tlb = 0.0, s = 0.0, zlb = 0.0;
    double zn1[5] = {};
    double tn1[5] = {};
    double tgn1[2] = {};
};

double zeta(double re, double zz, double zl) {
    return (zz - zl) * (re + zl) / (re + zz);
}

/// DENSU: the density of a gas of molar mass xm at alt (km) that has density dlb at zlb, and the
/// temperature tz there. tinf and tlb may differ from the profile's (anomalous oxygen).
double densu(const Context& c, const Thermosphere& th, double alt, double dlb, double tinf,
             double tlb, double xm, double alpha, double& tz) {
    const double re = c.re;
    const double zlb = th.zlb, s2 = th.s;
    double result = 1.0;
    // Joining altitude of Bates and spline.
    const double za = th.zn1[0];
    double z = std::max(alt, za);
    // Geopotential altitude difference from zlb.
    const double zg2 = zeta(re, z, zlb);
    // Bates temperature.
    const double tt = tinf - (tinf - tlb) * std::exp(-s2 * zg2);
    const double ta = tt;
    tz = tt;
    result = tz;
    double xs[5] = {}, ys[5] = {}, y2out[5] = {};
    double x = 0.0, z1 = 0.0, t1 = 0.0, zgdif = 0.0;
    if (alt < za) {
        // Temperature below za: the gradient at za from the Bates profile.
        double tn1[5], tgn1[2];
        std::copy(std::begin(th.tn1), std::end(th.tn1), tn1);
        std::copy(std::begin(th.tgn1), std::end(th.tgn1), tgn1);
        const double dta = (tinf - ta) * s2 * std::pow((re + zlb) / (re + za), 2);
        tgn1[0] = dta;
        tn1[0] = ta;
        z = std::max(alt, th.zn1[4]);
        z1 = th.zn1[0];
        const double z2 = th.zn1[4];
        t1 = tn1[0];
        const double t2 = tn1[4];
        // Geopotential difference from z1.
        const double zg = zeta(re, z, z1);
        zgdif = zeta(re, z2, z1);
        for (int k = 0; k < 5; ++k) {
            xs[k] = zeta(re, th.zn1[k], z1) / zgdif;
            ys[k] = 1.0 / tn1[k];
        }
        const double yd1 = -tgn1[0] / (t1 * t1) * zgdif;
        const double yd2 = -tgn1[1] / (t2 * t2) * zgdif * std::pow((re + z2) / (re + z1), 2);
        spline(xs, ys, yd1, yd2, y2out);
        x = zg / zgdif;
        const double y = splint(xs, ys, y2out, x);
        tz = 1.0 / y;
        result = tz;
    }
    if (xm == 0.0) {
        return result;
    }
    // Density above za.
    double glb = c.gsurf / std::pow(1.0 + zlb / re, 2);
    const double gamma = xm * glb / (s2 * rgas * tinf);
    double expl = std::exp(-s2 * gamma * zg2);
    if (expl > 50.0 || tt <= 0.0) {
        expl = 50.0;
    }
    result = dlb * std::pow(tlb / tt, 1.0 + alpha + gamma) * expl;
    if (alt >= za) {
        return result;
    }
    // Density below za.
    glb = c.gsurf / std::pow(1.0 + z1 / re, 2);
    const double gamm = xm * glb * zgdif / rgas;
    const double yi = splini(xs, ys, y2out, x);
    expl = gamm * yi;
    if (expl > 50.0 || tz <= 0.0) {
        expl = 50.0;
    }
    return result * std::pow(t1 / tz, 1.0 + alpha) * std::exp(-expl);
}

/// The temperature profiles below 72.5 km (COMMON/MESO7/ TN2, TGN2, TN3, TGN3).
struct Middle {
    double zn2[4] = {72.5, 55.0, 45.0, 32.5};
    double tn2[4] = {};
    double tgn2[2] = {};
    double zn3[5] = {32.5, 20.0, 15.0, 10.0, 0.0};
    double tn3[5] = {};
    double tgn3[2] = {};
};

/// One stretch of DENSM: the temperature at alt from a spline through the nodes, and the density
/// d0 carried down to alt.
template <std::size_t N>
void densm_stretch(const Context& c, double alt, double z_lowest, const double (&zn)[N],
                   const double (&tn)[N], const double (&tgn)[2], double xm, double& density,
                   double& tz) {
    const double re = c.re;
    const double z = std::max(alt, z_lowest);
    const double z1 = zn[0], z2 = zn[N - 1];
    const double t1 = tn[0], t2 = tn[N - 1];
    const double zg = zeta(re, z, z1);
    const double zgdif = zeta(re, z2, z1);
    double xs[N], ys[N], y2out[N];
    for (std::size_t k = 0; k < N; ++k) {
        xs[k] = zeta(re, zn[k], z1) / zgdif;
        ys[k] = 1.0 / tn[k];
    }
    const double yd1 = -tgn[0] / (t1 * t1) * zgdif;
    const double yd2 = -tgn[1] / (t2 * t2) * zgdif * std::pow((re + z2) / (re + z1), 2);
    spline(xs, ys, yd1, yd2, y2out);
    const double x = zg / zgdif;
    const double y = splint(xs, ys, y2out, x);
    tz = 1.0 / y;
    if (xm == 0.0) {
        return;
    }
    const double glb = c.gsurf / std::pow(1.0 + z1 / re, 2);
    const double gamm = xm * glb * zgdif / rgas;
    const double yi = splini(xs, ys, y2out, x);
    double expl = gamm * yi;
    if (expl > 50.0) {
        expl = 50.0;
    }
    density = density * (t1 / tz) * std::exp(-expl);
}

/// DENSM: temperature and density of the lower atmosphere.
double densm(const Context& c, const Middle& m, double alt, double d0, double xm, double& tz) {
    double density = d0;
    if (alt > m.zn2[0]) {
        return xm == 0.0 ? tz : density;
    }
    // Stratosphere and mesosphere.
    densm_stretch(c, alt, m.zn2[3], m.zn2, m.tn2, m.tgn2, xm, density, tz);
    if (alt <= m.zn3[0]) {
        // Troposphere and stratosphere.
        densm_stretch(c, alt, alt, m.zn3, m.tn3, m.tgn3, xm, density, tz);
    }
    return xm == 0.0 ? tz : density;
}

/// DNET: the turbopause correction, joining the diffusive density dd and the fully mixed dm.
double dnet(double dd, double dm, double zhm, double xmm, double xm) {
    const double a = zhm / (xmm - xm);
    if (!(dm > 0.0 && dd > 0.0)) {
        if (dd == 0.0 && dm == 0.0) {
            dd = 1.0;
        }
        if (dm == 0.0) {
            return dd;
        }
        if (dd == 0.0) {
            return dm;
        }
    }
    const double ylog = a * std::log(dm / dd);
    if (ylog < -10.0) {
        return dd;
    }
    if (ylog > 10.0) {
        return dm;
    }
    return dd * std::pow(1.0 + std::exp(ylog), 1.0 / a);
}

/// CCOR: chemistry and dissociation correction.
double ccor(double alt, double r, double h1, double zh) {
    const double e = (alt - zh) / h1;
    double v = 0.0;
    if (e > 70.0) {
        v = 0.0;
    } else if (e < -70.0) {
        v = r;
    } else {
        v = r / (1.0 + std::exp(e));
    }
    return std::exp(v);
}

/// CCOR2: the O and O2 chemistry and dissociation correction.
double ccor2(double alt, double r, double h1, double zh, double h2) {
    const double e1 = (alt - zh) / h1;
    const double e2 = (alt - zh) / h2;
    double v = 0.0;
    if (e1 > 70.0 || e2 > 70.0) {
        v = 0.0;
    } else if (e1 < -70.0 && e2 < -70.0) {
        v = r;
    } else {
        v = r / (1.0 + 0.5 * (std::exp(e1) + std::exp(e2)));
    }
    return std::exp(v);
}

/// SCALH: scale height, km.
double scalh(const Context& c, double alt, double xm, double temp) {
    const double g = c.gsurf / std::pow(1.0 + alt / c.re, 2);
    return rgas * temp / (g * xm);
}

/// What GTS7 hands to GTD7: densities (cm^-3, g/cm^3), temperatures, and the values GTD7 reads
/// from common blocks.
struct Upper {
    double d[10] = {}; // D(1) to D(9)
    double t[3] = {};  // T(1), T(2)
    double dm28 = 0.0; // COMMON/DMIX/ DM28
    Thermosphere th;   // COMMON/MESO7/ TN1, TGN1
};

/// GTS7: the thermosphere, for altitudes of 72.5 km and more.
Upper gts7(const Context& c, double alt) {
    const auto& cf = coefficients;
    auto PTM = [&](int i) {
        return cf.ptm[static_cast<std::size_t>(i - 1)];
    };
    auto PDM = [&](int i, int k) {
        return cf.pdm[static_cast<std::size_t>(k - 1)][static_cast<std::size_t>(i - 1)];
    };
    auto PDL = [&](int i, int k) {
        return cf.pdl[static_cast<std::size_t>(k - 1)][static_cast<std::size_t>(i - 1)];
    };
    auto PD = [&](int k) {
        return cf.pd[static_cast<std::size_t>(k - 1)].data();
    };
    constexpr double alpha[10] = {0.0, -0.38, 0.0, 0.0, 0.0, 0.17, 0.0, -0.38, 0.0, 0.0};
    constexpr double altl[9] = {0.0, 200.0, 300.0, 160.0, 250.0, 240.0, 450.0, 320.0, 450.0};

    Upper u;
    Thermosphere& th = u.th;
    const double za = PDL(16, 2);
    th.zn1[0] = za;
    th.zn1[1] = 110.0;
    th.zn1[2] = 100.0;
    th.zn1[3] = 90.0;
    th.zn1[4] = 72.5;
    // Variations of the exospheric temperature do not matter below za.
    double tinf = PTM(1) * cf.pt[0];
    if (alt > th.zn1[0]) {
        tinf = PTM(1) * cf.pt[0] * (1.0 + globe7(c, cf.pt.data()).value);
    }
    u.t[1] = tinf;
    // Variations of the gradient do not matter below zn1(5).
    double g0 = PTM(4) * cf.ps[0];
    if (alt > th.zn1[4]) {
        g0 = PTM(4) * cf.ps[0] * (1.0 + globe7(c, cf.ps.data()).value);
    }
    const Globe tlb_globe = globe7(c, PD(4));
    const double tlb = PTM(2) * (1.0 + tlb_globe.value) * PD(4)[0];
    const double s = g0 / (tinf - tlb);
    // Variations of the temperatures of the lower thermosphere do not matter for density above
    // 300 km. GLOB7S reads the magnetic activity of the GLOBE7 for tlb.
    const double apdf = tlb_globe.apdf, apt = tlb_globe.apt;
    const double* ptl1 = cf.ptl[0].data();
    const double* ptl2 = cf.ptl[1].data();
    const double* ptl3 = cf.ptl[2].data();
    const double* ptl4 = cf.ptl[3].data();
    const double* pma9 = cf.pma[8].data();
    if (alt < 300.0) {
        th.tn1[1] = PTM(7) * ptl1[0] / (1.0 - glob7s(c, ptl1, apdf, apt));
        th.tn1[2] = PTM(3) * ptl2[0] / (1.0 - glob7s(c, ptl2, apdf, apt));
        th.tn1[3] = PTM(8) * ptl3[0] / (1.0 - glob7s(c, ptl3, apdf, apt));
        th.tn1[4] = PTM(5) * ptl4[0] / (1.0 - glob7s(c, ptl4, apdf, apt));
        th.tgn1[1] = PTM(9) * pma9[0] * (1.0 + glob7s(c, pma9, apdf, apt)) * th.tn1[4] * th.tn1[4] /
                     std::pow(PTM(5) * ptl4[0], 2);
    } else {
        th.tn1[1] = PTM(7) * ptl1[0];
        th.tn1[2] = PTM(3) * ptl2[0];
        th.tn1[3] = PTM(8) * ptl3[0];
        th.tn1[4] = PTM(5) * ptl4[0];
        th.tgn1[1] = PTM(9) * pma9[0] * th.tn1[4] * th.tn1[4] / std::pow(PTM(5) * ptl4[0], 2);
    }
    th.tinf = tinf;
    th.tlb = tlb;
    th.s = s;
    th.zlb = PTM(6);

    // N2 variation factor at zlb.
    const double g28 = globe7(c, PD(3)).value;
    // Variation of the turbopause height.
    const double zhf = PDL(25, 2) * (1.0 + PDL(25, 1) * std::sin(dgtr * c.lat) *
                                               std::cos(dr * (c.day - cf.pt[13])));
    const double xmm = PDM(5, 3);
    const double z = alt;
    double tz = 0.0; // the Fortran's TZ, a temperature not used
    double& t2 = u.t[2];
    double* d = u.d;

    // N2: diffusive density at zlb and at alt.
    const double db28 = PDM(1, 3) * std::exp(g28) * PD(3)[0];
    d[3] = densu(c, th, z, db28, tinf, tlb, 28.0, alpha[3], t2);
    // Turbopause.
    const double zh28 = PDM(3, 3) * zhf;
    const double zhm28 = PDM(4, 3) * PDL(6, 2);
    const double xmd = 28.0 - xmm;
    // Mixed density at zlb.
    const double b28 = densu(c, th, zh28, db28, tinf, tlb, xmd, alpha[3] - 1.0, tz);
    if (z <= altl[3]) {
        // Mixed density at alt, and the net density.
        u.dm28 = densu(c, th, z, b28, tinf, tlb, xmm, alpha[3], tz);
        d[3] = dnet(d[3], u.dm28, zhm28, xmm, 28.0);
    }

    // He.
    const double g4 = globe7(c, PD(1)).value;
    const double db04 = PDM(1, 1) * std::exp(g4) * PD(1)[0];
    d[1] = densu(c, th, z, db04, tinf, tlb, 4.0, alpha[1], t2);
    if (z <= altl[1]) {
        const double zh04 = PDM(3, 1);
        const double b04 = densu(c, th, zh04, db04, tinf, tlb, 4.0 - xmm, alpha[1] - 1.0, t2);
        const double dm04 = densu(c, th, z, b04, tinf, tlb, xmm, 0.0, t2);
        d[1] = dnet(d[1], dm04, zhm28, xmm, 4.0);
        // Correction to the specified mixing ratio at the ground.
        const double rl = std::log(b28 * PDM(2, 1) / b04);
        const double zc04 = PDM(5, 1) * PDL(1, 2);
        const double hc04 = PDM(6, 1) * PDL(2, 2);
        d[1] *= ccor(z, rl, hc04, zc04);
    }

    // O.
    const double g16 = globe7(c, PD(2)).value;
    const double db16 = PDM(1, 2) * std::exp(g16) * PD(2)[0];
    d[2] = densu(c, th, z, db16, tinf, tlb, 16.0, alpha[2], t2);
    if (z <= altl[2]) {
        const double zh16 = PDM(3, 2);
        const double b16 = densu(c, th, zh16, db16, tinf, tlb, 16.0 - xmm, alpha[2] - 1.0, t2);
        const double dm16 = densu(c, th, z, b16, tinf, tlb, xmm, 0.0, t2);
        d[2] = dnet(d[2], dm16, zhm28, xmm, 16.0);
        const double rl = PDM(2, 2) * PDL(17, 2) * (1.0 + PDL(24, 1) * (c.f107a - 150.0));
        const double hc16 = PDM(6, 2) * PDL(4, 2);
        const double zc16 = PDM(5, 2) * PDL(3, 2);
        const double hc216 = PDM(6, 2) * PDL(5, 2);
        d[2] *= ccor2(z, rl, hc16, zc16, hc216);
        // Chemistry correction.
        const double hcc16 = PDM(8, 2) * PDL(14, 2);
        const double zcc16 = PDM(7, 2) * PDL(13, 2);
        const double rc16 = PDM(4, 2) * PDL(15, 2);
        d[2] *= ccor(z, rc16, hcc16, zcc16);
    }

    // O2.
    const double g32 = globe7(c, PD(5)).value;
    const double db32 = PDM(1, 4) * std::exp(g32) * PD(5)[0];
    d[4] = densu(c, th, z, db32, tinf, tlb, 32.0, alpha[4], t2);
    if (z <= altl[4]) {
        const double zh32 = PDM(3, 4);
        const double b32 = densu(c, th, zh32, db32, tinf, tlb, 32.0 - xmm, alpha[4] - 1.0, t2);
        const double dm32 = densu(c, th, z, b32, tinf, tlb, xmm, 0.0, t2);
        d[4] = dnet(d[4], dm32, zhm28, xmm, 32.0);
        const double rl = std::log(b28 * PDM(2, 4) / b32);
        const double hc32 = PDM(6, 4) * PDL(8, 2);
        const double zc32 = PDM(5, 4) * PDL(7, 2);
        d[4] *= ccor(z, rl, hc32, zc32);
    }
    // Correction for the general departure from diffusive equilibrium above zlb.
    {
        const double hcc32 = PDM(8, 4) * PDL(23, 2);
        const double hcc232 = PDM(8, 4) * PDL(23, 1);
        const double zcc32 = PDM(7, 4) * PDL(22, 2);
        const double rc32 = PDM(4, 4) * PDL(24, 2) * (1.0 + PDL(24, 1) * (c.f107a - 150.0));
        d[4] *= ccor2(z, rc32, hcc32, zcc32, hcc232);
    }

    // Ar.
    const double g40 = globe7(c, PD(6)).value;
    const double db40 = PDM(1, 5) * std::exp(g40) * PD(6)[0];
    d[5] = densu(c, th, z, db40, tinf, tlb, 40.0, alpha[5], t2);
    if (z <= altl[5]) {
        const double zh40 = PDM(3, 5);
        const double b40 = densu(c, th, zh40, db40, tinf, tlb, 40.0 - xmm, alpha[5] - 1.0, t2);
        const double dm40 = densu(c, th, z, b40, tinf, tlb, xmm, 0.0, t2);
        d[5] = dnet(d[5], dm40, zhm28, xmm, 40.0);
        const double rl = std::log(b28 * PDM(2, 5) / b40);
        const double hc40 = PDM(6, 5) * PDL(10, 2);
        const double zc40 = PDM(5, 5) * PDL(9, 2);
        d[5] *= ccor(z, rl, hc40, zc40);
    }

    // H.
    const double g1 = globe7(c, PD(7)).value;
    const double db01 = PDM(1, 6) * std::exp(g1) * PD(7)[0];
    d[7] = densu(c, th, z, db01, tinf, tlb, 1.0, alpha[7], t2);
    if (z <= altl[7]) {
        const double zh01 = PDM(3, 6);
        const double b01 = densu(c, th, zh01, db01, tinf, tlb, 1.0 - xmm, alpha[7] - 1.0, t2);
        const double dm01 = densu(c, th, z, b01, tinf, tlb, xmm, 0.0, t2);
        d[7] = dnet(d[7], dm01, zhm28, xmm, 1.0);
        const double rl = std::log(b28 * PDM(2, 6) * std::abs(PDL(18, 2)) / b01);
        const double hc01 = PDM(6, 6) * PDL(12, 2);
        const double zc01 = PDM(5, 6) * PDL(11, 2);
        d[7] *= ccor(z, rl, hc01, zc01);
        const double hcc01 = PDM(8, 6) * PDL(20, 2);
        const double zcc01 = PDM(7, 6) * PDL(19, 2);
        const double rc01 = PDM(4, 6) * PDL(21, 2);
        d[7] *= ccor(z, rc01, hcc01, zcc01);
    }

    // N.
    const double g14 = globe7(c, PD(8)).value;
    const double db14 = PDM(1, 7) * std::exp(g14) * PD(8)[0];
    d[8] = densu(c, th, z, db14, tinf, tlb, 14.0, alpha[8], t2);
    if (z <= altl[8]) {
        const double zh14 = PDM(3, 7);
        const double b14 = densu(c, th, zh14, db14, tinf, tlb, 14.0 - xmm, alpha[8] - 1.0, t2);
        const double dm14 = densu(c, th, z, b14, tinf, tlb, xmm, 0.0, t2);
        d[8] = dnet(d[8], dm14, zhm28, xmm, 14.0);
        const double rl = std::log(b28 * PDM(2, 7) * std::abs(PDL(3, 1)) / b14);
        const double hc14 = PDM(6, 7) * PDL(2, 1);
        const double zc14 = PDM(5, 7) * PDL(1, 1);
        d[8] *= ccor(z, rl, hc14, zc14);
        const double hcc14 = PDM(8, 7) * PDL(5, 1);
        const double zcc14 = PDM(7, 7) * PDL(4, 1);
        const double rc14 = PDM(4, 7) * PDL(6, 1);
        d[8] *= ccor(z, rc14, hcc14, zcc14);
    }

    // Anomalous oxygen.
    const double g16h = globe7(c, PD(9)).value;
    const double db16h = PDM(1, 8) * std::exp(g16h) * PD(9)[0];
    const double tho = PDM(10, 8) * PDL(7, 1);
    double t2_unused = 0.0;
    const double dd = densu(c, th, z, db16h, tho, tho, 16.0, alpha[9], t2_unused);
    const double zsht = PDM(6, 8);
    const double zmho = PDM(5, 8);
    const double zsho = scalh(c, zmho, 16.0, tho);
    d[9] = dd * std::exp(-zsht / zsho * (std::exp(-(z - zmho) / zsht) - 1.0));

    // Total mass density.
    d[6] = amu_grams * (4.0 * d[1] + 16.0 * d[2] + 28.0 * d[3] + 32.0 * d[4] + 40.0 * d[5] + d[7] +
                        14.0 * d[8]);
    return u;
}

} // namespace

Nrlmsise00Output nrlmsise00(const Nrlmsise00Input& in) noexcept {
    const auto& cf = coefficients;
    auto PMA = [&](int i, int k) {
        return cf.pma[static_cast<std::size_t>(k - 1)][static_cast<std::size_t>(i - 1)];
    };
    auto PAVGM = [&](int i) {
        return cf.pavgm[static_cast<std::size_t>(i - 1)];
    };
    auto PDM = [&](int i, int k) {
        return cf.pdm[static_cast<std::size_t>(k - 1)][static_cast<std::size_t>(i - 1)];
    };
    const Context c = make_context(in);
    Middle m;
    constexpr double zmix = 62.5;
    const double alt = in.altitude;
    const double xmm = PDM(5, 3);

    // The thermosphere and mesosphere, above zn2(1).
    const double altt = std::max(alt, m.zn2[0]);
    const Upper up = gts7(c, altt);
    const double dm28m = up.dm28;
    double d[10] = {};
    double t1 = up.t[1], t2 = up.t[2];
    if (alt >= m.zn2[0]) {
        std::copy(std::begin(up.d), std::end(up.d), d);
    } else {
        // The lower mesosphere and upper stratosphere, between zn3(1) and zn2(1): the inverse
        // temperature at the nodes is a linear function of spherical harmonics. GLOB7S reads
        // magnetic activity here, but the coefficients of these nodes have none.
        auto pma = [&](int k) {
            return cf.pma[static_cast<std::size_t>(k - 1)].data();
        };
        m.tgn2[0] = up.th.tgn1[1];
        m.tn2[0] = up.th.tn1[4];
        m.tn2[1] = PMA(1, 1) * PAVGM(1) / (1.0 - glob7s(c, pma(1), 0.0, 0.0));
        m.tn2[2] = PMA(1, 2) * PAVGM(2) / (1.0 - glob7s(c, pma(2), 0.0, 0.0));
        m.tn2[3] = PMA(1, 3) * PAVGM(3) / (1.0 - glob7s(c, pma(3), 0.0, 0.0));
        m.tgn2[1] = PAVGM(9) * PMA(1, 10) * (1.0 + glob7s(c, pma(10), 0.0, 0.0)) * m.tn2[3] *
                    m.tn2[3] / std::pow(PMA(1, 3) * PAVGM(3), 2);
        m.tn3[0] = m.tn2[3];
        if (alt <= m.zn3[0]) {
            // The lower stratosphere and troposphere, below zn3(1).
            m.tgn3[0] = m.tgn2[1];
            m.tn3[1] = PMA(1, 4) * PAVGM(4) / (1.0 - glob7s(c, pma(4), 0.0, 0.0));
            m.tn3[2] = PMA(1, 5) * PAVGM(5) / (1.0 - glob7s(c, pma(5), 0.0, 0.0));
            m.tn3[3] = PMA(1, 6) * PAVGM(6) / (1.0 - glob7s(c, pma(6), 0.0, 0.0));
            m.tn3[4] = PMA(1, 7) * PAVGM(7) / (1.0 - glob7s(c, pma(7), 0.0, 0.0));
            m.tgn3[1] = PMA(1, 8) * PAVGM(8) * (1.0 + glob7s(c, pma(8), 0.0, 0.0)) * m.tn3[4] *
                        m.tn3[4] / std::pow(PMA(1, 7) * PAVGM(7), 2);
        }
        // A linear transition to full mixing below zn2(1).
        double dmc = 0.0;
        if (alt > zmix) {
            dmc = 1.0 - (m.zn2[0] - alt) / (m.zn2[0] - zmix);
        }
        const double dz28 = up.d[3];
        double tz = 0.0;
        // N2.
        double dmr = up.d[3] / dm28m - 1.0;
        d[3] = densm(c, m, alt, dm28m, xmm, tz);
        d[3] = d[3] * (1.0 + dmr * dmc);
        // He.
        dmr = up.d[1] / (dz28 * PDM(2, 1)) - 1.0;
        d[1] = d[3] * PDM(2, 1) * (1.0 + dmr * dmc);
        // O, H, N and anomalous oxygen are zero.
        // O2.
        dmr = up.d[4] / (dz28 * PDM(2, 4)) - 1.0;
        d[4] = d[3] * PDM(2, 4) * (1.0 + dmr * dmc);
        // Ar.
        dmr = up.d[5] / (dz28 * PDM(2, 5)) - 1.0;
        d[5] = d[3] * PDM(2, 5) * (1.0 + dmr * dmc);
        d[6] = amu_grams * (4.0 * d[1] + 16.0 * d[2] + 28.0 * d[3] + 32.0 * d[4] + 40.0 * d[5] +
                            d[7] + 14.0 * d[8]);
        t2 = tz;
    }
    Nrlmsise00Output out;
    constexpr double per_cm3 = 1.0e6;   // 1/cm^3 to 1/m^3
    constexpr double g_per_cm3 = 1.0e3; // g/cm^3 to kg/m^3
    out.he = d[1] * per_cm3;
    out.o = d[2] * per_cm3;
    out.n2 = d[3] * per_cm3;
    out.o2 = d[4] * per_cm3;
    out.ar = d[5] * per_cm3;
    out.h = d[7] * per_cm3;
    out.n = d[8] * per_cm3;
    out.anomalous_o = d[9] * per_cm3;
    out.density = d[6] * g_per_cm3;
    out.effective_density = amu_grams *
                            (4.0 * d[1] + 16.0 * d[2] + 28.0 * d[3] + 32.0 * d[4] + 40.0 * d[5] +
                             d[7] + 14.0 * d[8] + 16.0 * d[9]) *
                            g_per_cm3;
    out.exospheric_temperature = t1;
    out.temperature = t2;
    return out;
}

} // namespace flukt
