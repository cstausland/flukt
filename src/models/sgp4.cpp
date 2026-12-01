// SGP4/SDP4 after Vallado, Crawford, Hujsak and Kelso, "Revisiting Spacetrack Report #3"
// (AIAA 2006-6753), written anew from its equations; "improved" mode, WGS-72 constants.

#include <flukt/core/error.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/models/sgp4.hpp>
#include <flukt/sim/frames.hpp>
#include <flukt/time/time.hpp>

#include <cctype>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>

namespace flukt {

namespace {

constexpr double pi = std::numbers::pi;
constexpr double twopi = 2.0 * pi;
constexpr double deg2rad = pi / 180.0;
constexpr double x2o3 = 2.0 / 3.0;

// WGS-72, as TLEs are made.
constexpr double mu = 398600.8;            // km^3/s^2
constexpr double radiusearthkm = 6378.135; // km
const double xke = 60.0 / std::sqrt(radiusearthkm * radiusearthkm * radiusearthkm / mu);
constexpr double j2 = 0.001082616;
constexpr double j3 = -0.00000253881;
constexpr double j4 = -0.00000165597;
constexpr double j3oj2 = j3 / j2;

/// C's fmod, which keeps the sign of x, as the theory uses it.
double fmod2pi(double x) {
    return std::fmod(x, twopi);
}

/// What dscom computes for dsinit and for the object's own terms.
struct Common {
    double snodm, cnodm, sinim, cosim, sinomm, cosomm, day, em, emsq, gam, rtemsq;
    double s1, s2, s3, s4, s5, s6, s7, ss1, ss2, ss3, ss4, ss5, ss6, ss7;
    double sz1, sz2, sz3, sz11, sz12, sz13, sz21, sz22, sz23, sz31, sz32, sz33;
    double z1, z2, z3, z11, z12, z13, z21, z22, z23, z31, z32, z33;
    double nm;
};

/// A field of a TLE line, by 1-based columns (inclusive), without surrounding blanks.
std::string field(std::string_view line, std::size_t from, std::size_t to) {
    if (line.size() < to) {
        throw Error("a TLE line is too short: it needs " + std::to_string(to) + " characters");
    }
    std::string s(line.substr(from - 1, to - from + 1));
    const auto b = s.find_first_not_of(' ');
    const auto e = s.find_last_not_of(' ');
    return b == std::string::npos ? std::string() : s.substr(b, e - b + 1);
}

double number(const std::string& s, const std::string& what) {
    try {
        std::size_t used = 0;
        const double x = std::stod(s, &used);
        if (used != s.size()) {
            throw std::invalid_argument(s);
        }
        return x;
    } catch (const std::exception&) {
        throw Error("the TLE's " + what + " is not a number: '" + s + "'");
    }
}

/// A number written as in TLEs with an implied decimal point and an exponent: " 12345-3" is
/// 0.12345e-3.
double exponent_number(std::string_view line, std::size_t col, const std::string& what) {
    const std::string raw(line.substr(col - 1, 8)); // sign, five digits, exponent sign and digit
    std::string mantissa = raw.substr(0, 6);
    std::string exponent = raw.substr(6, 2);
    for (char& ch : mantissa) {
        if (ch == ' ') {
            ch = '0';
        }
    }
    const char sign = mantissa[0] == '-' ? '-' : '+';
    const std::string digits = (mantissa[0] == '-' || mantissa[0] == '+' || mantissa[0] == '0')
                                   ? mantissa.substr(1)
                                   : mantissa;
    if (exponent[0] == ' ') {
        exponent[0] = '+';
    }
    return number(std::string(1, sign) + "0." + digits + "e" + exponent, what);
}

} // namespace

double gmst1982(double jd_ut1, double fraction, double* rate) noexcept {
    // GMST = 67310.54841 s + (876600 h + 8640184.812866 s) T + 0.093104 s T^2 - 6.2e-6 s T^3,
    // with T in Julian centuries of UT1 since J2000. The 876600 h T are the whole days since
    // J2000 and their fraction, which is taken from the two parts of the date apart, for
    // precision.
    const double t = ((jd_ut1 - 2451545.0) + fraction) / 36525.0;
    const double g = 67310.54841 + (8640184.812866 + (0.093104 - 6.2e-6 * t) * t) * t;
    double turns = std::fmod(std::fmod(jd_ut1, 1.0) + std::fmod(fraction, 1.0) + g / 86400.0, 1.0);
    if (turns < 0.0) {
        turns += 1.0;
    }
    if (rate != nullptr) {
        const double dg = 8640184.812866 + (2.0 * 0.093104 - 3.0 * 6.2e-6 * t) * t;
        *rate = twopi * (1.0 + dg / (86400.0 * 36525.0)) / 86400.0;
    }
    return turns * twopi;
}

double Sgp4::seconds_until(const Epoch& epoch) const {
    const JulianDate tle{jd_, jd_fraction_};
    if (!has_time_scales()) {
        return epoch.utc.seconds_since(tle);
    }
    return epoch.tai.seconds_since(to_tai(DateInScale{tle, TimeScale::utc}));
}

void teme_to_fixed(const FrameSetup& f, double t, Vec3& position, Vec3& velocity) noexcept {
    const BodyOrientation& o = *f.orientation;
    const JulianDate ut1 = f.epoch->tai.plus_seconds(t + o.ut1_minus_tai(t));
    double rate = 0.0;
    const double theta = gmst1982(ut1.day, ut1.fraction, &rate);
    // Rad per second of simulation time, which runs as TAI.
    const double omega = rate * (1.0 + o.ut1_rate(t));
    const double c = std::cos(theta), s = std::sin(theta);
    const Vec3 r_pef{c * position.x + s * position.y, -s * position.x + c * position.y, position.z};
    const Vec3 v_pef = Vec3{c * velocity.x + s * velocity.y, -s * velocity.x + c * velocity.y,
                            velocity.z} -
                       cross(Vec3{0.0, 0.0, omega}, r_pef);
    // W maps fixed components to the terrestrial intermediate frame, which the pseudo-Earth-
    // fixed frame stands for here.
    const Mat3 w = o.polar_motion(t);
    position = transpose_times(w, r_pef);
    velocity = transpose_times(w, v_pef);
}

std::string Sgp4::error_text(int error) {
    switch (error) {
    case 1:
        return "SGP4: the mean eccentricity is out of range";
    case 2:
        return "SGP4: the mean motion fell below zero";
    case 3:
        return "SGP4: the perturbed eccentricity is out of range";
    case 4:
        return "SGP4: the semi-latus rectum fell below zero";
    case 6:
        return "SGP4: the orbit has decayed";
    default:
        return "SGP4: error " + std::to_string(error);
    }
}

Sgp4::Sgp4(std::string_view line1, std::string_view line2) {
    // Trailing carriage returns and blanks are not part of the lines.
    while (!line1.empty() && (line1.back() == '\r' || line1.back() == ' ')) {
        line1.remove_suffix(1);
    }
    while (!line2.empty() && (line2.back() == '\r' || line2.back() == ' ')) {
        line2.remove_suffix(1);
    }
    if (line1.size() < 61 || line1[0] != '1' || line2.size() < 63 || line2[0] != '2') {
        throw Error("a TLE is two lines of 69 characters, the first starting with '1' and the "
                    "second with '2'");
    }
    if (field(line1, 3, 7) != field(line2, 3, 7)) {
        throw Error("the two lines of a TLE have different catalogue numbers: '" +
                    field(line1, 3, 7) + "' and '" + field(line2, 3, 7) + "'");
    }
    // The catalogue number, with the Alpha-5 letters for numbers above 99999.
    std::string num = field(line1, 3, 7);
    if (!num.empty() && std::isalpha(static_cast<unsigned char>(num[0])) != 0) {
        const char c = static_cast<char>(std::toupper(static_cast<unsigned char>(num[0])));
        int value = c - 'A' + 10;
        if (c > 'I') {
            --value;
        }
        if (c > 'O') {
            --value;
        }
        satnum_ = value * 10000 + static_cast<int>(number(num.substr(1), "catalogue number"));
    } else {
        satnum_ = static_cast<int>(number(num, "catalogue number"));
    }
    const int epochyr = static_cast<int>(number(field(line1, 19, 20), "epoch year"));
    const double epochdays = number(field(line1, 21, 32), "epoch day");
    bstar_ = exponent_number(line1, 54, "drag term (B*)");
    inclo_ = number(field(line2, 9, 16), "inclination") * deg2rad;
    nodeo_ = number(field(line2, 18, 25), "right ascension of the node") * deg2rad;
    std::string ecc = field(line2, 27, 33);
    for (char& ch : ecc) {
        if (ch == ' ') {
            ch = '0';
        }
    }
    ecco_ = number("0." + ecc, "eccentricity");
    argpo_ = number(field(line2, 35, 42), "argument of perigee") * deg2rad;
    mo_ = number(field(line2, 44, 51), "mean anomaly") * deg2rad;
    no_kozai_ = number(field(line2, 53, 63), "mean motion") * twopi / 1440.0; // rad/min

    // The epoch: day 1.0 is 1 January, 0 h UTC.
    const int year = epochyr + (epochyr < 57 ? 2000 : 1900);
    const double jan1 = 367.0 * year - std::floor(7.0 * (year + std::floor(10.0 / 12.0)) * 0.25) +
                        std::floor(275.0 / 9.0) + 1.0 + 1721013.5;
    const double whole = std::floor(epochdays);
    jd_ = jan1 + whole - 1.0;
    jd_fraction_ = epochdays - whole;
    // As Vallado's code and the propagators that follow it do, the epoch is rounded through a
    // whole Julian date (to some 40 microseconds): the deep-space terms of the reference
    // results depend on that rounding by up to some millimetres.
    epoch_ = (jd_ + jd_fraction_) - 2433281.5;
    init();
}

void Sgp4::init() {
    constexpr double temp4 = 1.5e-12;
    const double ss = 78.0 / radiusearthkm + 1.0;
    const double qzms2t = std::pow((120.0 - 78.0) / radiusearthkm, 4);

    // initl: the orbit's constants, and the mean motion without Kozai's term.
    const double eccsq = ecco_ * ecco_;
    const double omeosq = 1.0 - eccsq;
    const double rteosq = std::sqrt(omeosq);
    const double cosio = std::cos(inclo_);
    const double cosio2 = cosio * cosio;
    const double ak = std::pow(xke / no_kozai_, x2o3);
    const double d1 = 0.75 * j2 * (3.0 * cosio2 - 1.0) / (rteosq * omeosq);
    double del = d1 / (ak * ak);
    const double adel = ak * (1.0 - del * del - del * (1.0 / 3.0 + 134.0 * del * del / 81.0));
    del = d1 / (adel * adel);
    no_unkozai_ = no_kozai_ / (1.0 + del);
    const double ao = std::pow(xke / no_unkozai_, x2o3);
    const double sinio = std::sin(inclo_);
    const double po = ao * omeosq;
    const double con42 = 1.0 - 5.0 * cosio2;
    con41_ = -con42 - cosio2 - cosio2;
    const double posq = po * po;
    const double rp = ao * (1.0 - ecco_);
    gsto_ = gmst1982(epoch_ + 2433281.5);

    if (!(omeosq >= 0.0 || no_unkozai_ >= 0.0)) {
        throw Error(error_text(1));
    }
    isimp_ = rp < 220.0 / radiusearthkm + 1.0 ? 1 : 0;
    double sfour = ss;
    double qzms24 = qzms2t;
    const double perige = (rp - 1.0) * radiusearthkm;
    if (perige < 156.0) {
        sfour = perige - 78.0;
        if (perige < 98.0) {
            sfour = 20.0;
        }
        qzms24 = std::pow((120.0 - sfour) / radiusearthkm, 4);
        sfour = sfour / radiusearthkm + 1.0;
    }
    const double pinvsq = 1.0 / posq;
    const double tsi = 1.0 / (ao - sfour);
    eta_ = ao * ecco_ * tsi;
    const double etasq = eta_ * eta_;
    const double eeta = ecco_ * eta_;
    const double psisq = std::abs(1.0 - etasq);
    const double coef = qzms24 * std::pow(tsi, 4);
    const double coef1 = coef / std::pow(psisq, 3.5);
    const double cc2 = coef1 * no_unkozai_ *
                       (ao * (1.0 + 1.5 * etasq + eeta * (4.0 + etasq)) +
                        0.375 * j2 * tsi / psisq * con41_ * (8.0 + 3.0 * etasq * (8.0 + etasq)));
    cc1_ = bstar_ * cc2;
    double cc3 = 0.0;
    if (ecco_ > 1.0e-4) {
        cc3 = -2.0 * coef * tsi * j3oj2 * no_unkozai_ * sinio / ecco_;
    }
    x1mth2_ = 1.0 - cosio2;
    cc4_ = 2.0 * no_unkozai_ * coef1 * ao * omeosq *
           (eta_ * (2.0 + 0.5 * etasq) + ecco_ * (0.5 + 2.0 * etasq) -
            j2 * tsi / (ao * psisq) *
                (-3.0 * con41_ * (1.0 - 2.0 * eeta + etasq * (1.5 - 0.5 * eeta)) +
                 0.75 * x1mth2_ * (2.0 * etasq - eeta * (1.0 + etasq)) * std::cos(2.0 * argpo_)));
    cc5_ = 2.0 * coef1 * ao * omeosq * (1.0 + 2.75 * (etasq + eeta) + eeta * etasq);
    const double cosio4 = cosio2 * cosio2;
    const double temp1 = 1.5 * j2 * pinvsq * no_unkozai_;
    const double temp2 = 0.5 * temp1 * j2 * pinvsq;
    const double temp3 = -0.46875 * j4 * pinvsq * pinvsq * no_unkozai_;
    mdot_ = no_unkozai_ + 0.5 * temp1 * rteosq * con41_ +
            0.0625 * temp2 * rteosq * (13.0 - 78.0 * cosio2 + 137.0 * cosio4);
    argpdot_ = -0.5 * temp1 * con42 + 0.0625 * temp2 * (7.0 - 114.0 * cosio2 + 395.0 * cosio4) +
               temp3 * (3.0 - 36.0 * cosio2 + 49.0 * cosio4);
    const double xhdot1 = -temp1 * cosio;
    nodedot_ = xhdot1 + (0.5 * temp2 * (4.0 - 19.0 * cosio2) + 2.0 * temp3 * (3.0 - 7.0 * cosio2)) *
                            cosio;
    const double xpidot = argpdot_ + nodedot_;
    omgcof_ = bstar_ * cc3 * std::cos(argpo_);
    xmcof_ = 0.0;
    if (ecco_ > 1.0e-4) {
        xmcof_ = -x2o3 * coef * bstar_ / eeta;
    }
    nodecf_ = 3.5 * omeosq * xhdot1 * cc1_;
    t2cof_ = 1.5 * cc1_;
    if (std::abs(cosio + 1.0) > 1.5e-12) {
        xlcof_ = -0.25 * j3oj2 * sinio * (3.0 + 5.0 * cosio) / (1.0 + cosio);
    } else {
        xlcof_ = -0.25 * j3oj2 * sinio * (3.0 + 5.0 * cosio) / temp4;
    }
    aycof_ = -0.5 * j3oj2 * sinio;
    delmo_ = std::pow(1.0 + eta_ * std::cos(mo_), 3);
    sinmao_ = std::sin(mo_);
    x7thm1_ = 7.0 * cosio2 - 1.0;

    // The deep-space terms, for periods of 225 minutes and more.
    if (twopi / no_unkozai_ >= 225.0) {
        method_ = 'd';
        isimp_ = 1;
        const double tc = 0.0;
        // dscom: the solar and lunar terms.
        Common c{};
        {
            constexpr double zes = 0.01675, zel = 0.05490, c1ss = 2.9864797e-6;
            constexpr double c1l = 4.7968065e-7, zsinis = 0.39785416, zcosis = 0.91744867;
            constexpr double zcosgs = 0.1945905, zsings = -0.98088458;
            c.nm = no_unkozai_;
            c.em = ecco_;
            c.snodm = std::sin(nodeo_);
            c.cnodm = std::cos(nodeo_);
            c.sinomm = std::sin(argpo_);
            c.cosomm = std::cos(argpo_);
            c.sinim = std::sin(inclo_);
            c.cosim = std::cos(inclo_);
            c.emsq = c.em * c.em;
            const double betasq = 1.0 - c.emsq;
            c.rtemsq = std::sqrt(betasq);
            peo_ = pinco_ = plo_ = pgho_ = pho_ = 0.0;
            c.day = epoch_ + 18261.5 + tc / 1440.0;
            const double xnodce = fmod2pi(4.5236020 - 9.2422029e-4 * c.day);
            const double stem = std::sin(xnodce), ctem = std::cos(xnodce);
            const double zcosil = 0.91375164 - 0.03568096 * ctem;
            const double zsinil = std::sqrt(1.0 - zcosil * zcosil);
            const double zsinhl = 0.089683511 * stem / zsinil;
            const double zcoshl = std::sqrt(1.0 - zsinhl * zsinhl);
            c.gam = 5.8351514 + 0.0019443680 * c.day;
            double zx = 0.39785416 * stem / zsinil;
            const double zy = zcoshl * ctem + 0.91744867 * zsinhl * stem;
            zx = std::atan2(zx, zy);
            zx = c.gam + zx - xnodce;
            const double zcosgl = std::cos(zx), zsingl = std::sin(zx);
            double zcosg = zcosgs, zsing = zsings, zcosi = zcosis, zsini = zsinis;
            double zcosh = c.cnodm, zsinh = c.snodm, cc = c1ss;
            const double xnoi = 1.0 / c.nm;
            for (int lsflg = 1; lsflg <= 2; ++lsflg) {
                const double a1 = zcosg * zcosh + zsing * zcosi * zsinh;
                const double a3 = -zsing * zcosh + zcosg * zcosi * zsinh;
                const double a7 = -zcosg * zsinh + zsing * zcosi * zcosh;
                const double a8 = zsing * zsini;
                const double a9 = zsing * zsinh + zcosg * zcosi * zcosh;
                const double a10 = zcosg * zsini;
                const double a2 = c.cosim * a7 + c.sinim * a8;
                const double a4 = c.cosim * a9 + c.sinim * a10;
                const double a5 = -c.sinim * a7 + c.cosim * a8;
                const double a6 = -c.sinim * a9 + c.cosim * a10;
                const double x1 = a1 * c.cosomm + a2 * c.sinomm;
                const double x2 = a3 * c.cosomm + a4 * c.sinomm;
                const double x3 = -a1 * c.sinomm + a2 * c.cosomm;
                const double x4 = -a3 * c.sinomm + a4 * c.cosomm;
                const double x5 = a5 * c.sinomm;
                const double x6 = a6 * c.sinomm;
                const double x7 = a5 * c.cosomm;
                const double x8 = a6 * c.cosomm;
                c.z31 = 12.0 * x1 * x1 - 3.0 * x3 * x3;
                c.z32 = 24.0 * x1 * x2 - 6.0 * x3 * x4;
                c.z33 = 12.0 * x2 * x2 - 3.0 * x4 * x4;
                c.z1 = 3.0 * (a1 * a1 + a2 * a2) + c.z31 * c.emsq;
                c.z2 = 6.0 * (a1 * a3 + a2 * a4) + c.z32 * c.emsq;
                c.z3 = 3.0 * (a3 * a3 + a4 * a4) + c.z33 * c.emsq;
                c.z11 = -6.0 * a1 * a5 + c.emsq * (-24.0 * x1 * x7 - 6.0 * x3 * x5);
                c.z12 = -6.0 * (a1 * a6 + a3 * a5) +
                        c.emsq * (-24.0 * (x2 * x7 + x1 * x8) - 6.0 * (x3 * x6 + x4 * x5));
                c.z13 = -6.0 * a3 * a6 + c.emsq * (-24.0 * x2 * x8 - 6.0 * x4 * x6);
                c.z21 = 6.0 * a2 * a5 + c.emsq * (24.0 * x1 * x5 - 6.0 * x3 * x7);
                c.z22 = 6.0 * (a4 * a5 + a2 * a6) +
                        c.emsq * (24.0 * (x2 * x5 + x1 * x6) - 6.0 * (x4 * x7 + x3 * x8));
                c.z23 = 6.0 * a4 * a6 + c.emsq * (24.0 * x2 * x6 - 6.0 * x4 * x8);
                c.z1 = c.z1 + c.z1 + betasq * c.z31;
                c.z2 = c.z2 + c.z2 + betasq * c.z32;
                c.z3 = c.z3 + c.z3 + betasq * c.z33;
                c.s3 = cc * xnoi;
                c.s2 = -0.5 * c.s3 / c.rtemsq;
                c.s4 = c.s3 * c.rtemsq;
                c.s1 = -15.0 * c.em * c.s4;
                c.s5 = x1 * x3 + x2 * x4;
                c.s6 = x2 * x3 + x1 * x4;
                c.s7 = x2 * x4 - x1 * x3;
                if (lsflg == 1) {
                    c.ss1 = c.s1;
                    c.ss2 = c.s2;
                    c.ss3 = c.s3;
                    c.ss4 = c.s4;
                    c.ss5 = c.s5;
                    c.ss6 = c.s6;
                    c.ss7 = c.s7;
                    c.sz1 = c.z1;
                    c.sz2 = c.z2;
                    c.sz3 = c.z3;
                    c.sz11 = c.z11;
                    c.sz12 = c.z12;
                    c.sz13 = c.z13;
                    c.sz21 = c.z21;
                    c.sz22 = c.z22;
                    c.sz23 = c.z23;
                    c.sz31 = c.z31;
                    c.sz32 = c.z32;
                    c.sz33 = c.z33;
                    zcosg = zcosgl;
                    zsing = zsingl;
                    zcosi = zcosil;
                    zsini = zsinil;
                    zcosh = zcoshl * c.cnodm + zsinhl * c.snodm;
                    zsinh = c.snodm * zcoshl - c.cnodm * zsinhl;
                    cc = c1l;
                }
            }
            zmol_ = fmod2pi(4.7199672 + 0.22997150 * c.day - c.gam);
            zmos_ = fmod2pi(6.2565837 + 0.017201977 * c.day);
            se2_ = 2.0 * c.ss1 * c.ss6;
            se3_ = 2.0 * c.ss1 * c.ss7;
            si2_ = 2.0 * c.ss2 * c.sz12;
            si3_ = 2.0 * c.ss2 * (c.sz13 - c.sz11);
            sl2_ = -2.0 * c.ss3 * c.sz2;
            sl3_ = -2.0 * c.ss3 * (c.sz3 - c.sz1);
            sl4_ = -2.0 * c.ss3 * (-21.0 - 9.0 * c.emsq) * zes;
            sgh2_ = 2.0 * c.ss4 * c.sz32;
            sgh3_ = 2.0 * c.ss4 * (c.sz33 - c.sz31);
            sgh4_ = -18.0 * c.ss4 * zes;
            sh2_ = -2.0 * c.ss2 * c.sz22;
            sh3_ = -2.0 * c.ss2 * (c.sz23 - c.sz21);
            ee2_ = 2.0 * c.s1 * c.s6;
            e3_ = 2.0 * c.s1 * c.s7;
            xi2_ = 2.0 * c.s2 * c.z12;
            xi3_ = 2.0 * c.s2 * (c.z13 - c.z11);
            xl2_ = -2.0 * c.s3 * c.z2;
            xl3_ = -2.0 * c.s3 * (c.z3 - c.z1);
            xl4_ = -2.0 * c.s3 * (-21.0 - 9.0 * c.emsq) * zel;
            xgh2_ = 2.0 * c.s4 * c.z32;
            xgh3_ = 2.0 * c.s4 * (c.z33 - c.z31);
            xgh4_ = -18.0 * c.s4 * zel;
            xh2_ = -2.0 * c.s2 * c.z22;
            xh3_ = -2.0 * c.s2 * (c.z23 - c.z21);
        }
        // dpper at the start changes nothing (its terms are measured from the epoch).

        // dsinit: the secular rates of the solar and lunar terms, and the resonances.
        {
            constexpr double q22 = 1.7891679e-6, q31 = 2.1460748e-6, q33 = 2.2123015e-7;
            constexpr double root22 = 1.7891679e-6, root44 = 7.3636953e-9, root54 = 2.1765803e-9;
            constexpr double rptim = 4.37526908801129966e-3, root32 = 3.7393792e-7;
            constexpr double root52 = 1.1428639e-7, znl = 1.5835218e-4, zns = 1.19459e-5;
            double em = c.em, emsq = c.emsq, inclm = inclo_, nm = c.nm;
            const double cosim = c.cosim, sinim = c.sinim;
            irez_ = 0;
            if (nm < 0.0052359877 && nm > 0.0034906585) {
                irez_ = 1;
            }
            if (nm >= 8.26e-3 && nm <= 9.24e-3 && em >= 0.5) {
                irez_ = 2;
            }
            const double ses = c.ss1 * zns * c.ss5;
            const double sis = c.ss2 * zns * (c.sz11 + c.sz13);
            const double sls = -zns * c.ss3 * (c.sz1 + c.sz3 - 14.0 - 6.0 * emsq);
            const double sghs = c.ss4 * zns * (c.sz31 + c.sz33 - 6.0);
            double shs = -zns * c.ss2 * (c.sz21 + c.sz23);
            if (inclm < 5.2359877e-2 || inclm > pi - 5.2359877e-2) {
                shs = 0.0;
            }
            if (sinim != 0.0) {
                shs = shs / sinim;
            }
            const double sgs = sghs - cosim * shs;
            dedt_ = ses + c.s1 * znl * c.s5;
            didt_ = sis + c.s2 * znl * (c.z11 + c.z13);
            dmdt_ = sls - znl * c.s3 * (c.z1 + c.z3 - 14.0 - 6.0 * emsq);
            const double sghl = c.s4 * znl * (c.z31 + c.z33 - 6.0);
            double shll = -znl * c.s2 * (c.z21 + c.z23);
            if (inclm < 5.2359877e-2 || inclm > pi - 5.2359877e-2) {
                shll = 0.0;
            }
            domdt_ = sgs + sghl;
            dnodt_ = shs;
            if (sinim != 0.0) {
                domdt_ = domdt_ - cosim / sinim * shll;
                dnodt_ = dnodt_ + shll / sinim;
            }
            const double theta = fmod2pi(gsto_ + tc * rptim);
            if (irez_ != 0) {
                const double aonv = std::pow(nm / xke, x2o3);
                if (irez_ == 2) {
                    // Half-day resonance.
                    const double cosisq = cosim * cosim;
                    const double emo = em;
                    em = ecco_;
                    const double emsqo = emsq;
                    emsq = eccsq;
                    const double eoc = em * emsq;
                    const double g201 = -0.306 - (em - 0.64) * 0.440;
                    double g211, g310, g322, g410, g422, g520, g521, g532, g533;
                    if (em <= 0.65) {
                        g211 = 3.616 - 13.2470 * em + 16.2900 * emsq;
                        g310 = -19.302 + 117.3900 * em - 228.4190 * emsq + 156.5910 * eoc;
                        g322 = -18.9068 + 109.7927 * em - 214.6334 * emsq + 146.5816 * eoc;
                        g410 = -41.122 + 242.6940 * em - 471.0940 * emsq + 313.9530 * eoc;
                        g422 = -146.407 + 841.8800 * em - 1629.014 * emsq + 1083.4350 * eoc;
                        g520 = -532.114 + 3017.977 * em - 5740.032 * emsq + 3708.2760 * eoc;
                    } else {
                        g211 = -72.099 + 331.819 * em - 508.738 * emsq + 266.724 * eoc;
                        g310 = -346.844 + 1582.851 * em - 2415.925 * emsq + 1246.113 * eoc;
                        g322 = -342.585 + 1554.908 * em - 2366.899 * emsq + 1215.972 * eoc;
                        g410 = -1052.797 + 4758.686 * em - 7193.992 * emsq + 3651.957 * eoc;
                        g422 = -3581.690 + 16178.110 * em - 24462.770 * emsq + 12422.520 * eoc;
                        if (em > 0.715) {
                            g520 = -5149.66 + 29936.92 * em - 54087.36 * emsq + 31324.56 * eoc;
                        } else {
                            g520 = 1464.74 - 4664.75 * em + 3763.64 * emsq;
                        }
                    }
                    if (em < 0.7) {
                        g533 = -919.22770 + 4988.6100 * em - 9064.7700 * emsq + 5542.21 * eoc;
                        g521 = -822.71072 + 4568.6173 * em - 8491.4146 * emsq + 5337.524 * eoc;
                        g532 = -853.66600 + 4690.2500 * em - 8624.7700 * emsq + 5341.4 * eoc;
                    } else {
                        g533 = -37995.780 + 161616.52 * em - 229838.20 * emsq + 109377.94 * eoc;
                        g521 = -51752.104 + 218913.95 * em - 309468.16 * emsq + 146349.42 * eoc;
                        g532 = -40023.880 + 170470.89 * em - 242699.48 * emsq + 115605.82 * eoc;
                    }
                    const double sini2 = sinim * sinim;
                    const double f220 = 0.75 * (1.0 + 2.0 * cosim + cosisq);
                    const double f221 = 1.5 * sini2;
                    const double f321 = 1.875 * sinim * (1.0 - 2.0 * cosim - 3.0 * cosisq);
                    const double f322 = -1.875 * sinim * (1.0 + 2.0 * cosim - 3.0 * cosisq);
                    const double f441 = 35.0 * sini2 * f220;
                    const double f442 = 39.3750 * sini2 * sini2;
                    const double f522 =
                        9.84375 * sinim *
                        (sini2 * (1.0 - 2.0 * cosim - 5.0 * cosisq) +
                         0.33333333 * (-2.0 + 4.0 * cosim + 6.0 * cosisq));
                    const double f523 =
                        sinim * (4.92187512 * sini2 * (-2.0 - 4.0 * cosim + 10.0 * cosisq) +
                                 6.56250012 * (1.0 + 2.0 * cosim - 3.0 * cosisq));
                    const double f542 =
                        29.53125 * sinim *
                        (2.0 - 8.0 * cosim + cosisq * (-12.0 + 8.0 * cosim + 10.0 * cosisq));
                    const double f543 =
                        29.53125 * sinim *
                        (-2.0 - 8.0 * cosim + cosisq * (12.0 + 8.0 * cosim - 10.0 * cosisq));
                    const double xno2 = nm * nm;
                    const double ainv2 = aonv * aonv;
                    double t1 = 3.0 * xno2 * ainv2;
                    double t = t1 * root22;
                    d2201_ = t * f220 * g201;
                    d2211_ = t * f221 * g211;
                    t1 = t1 * aonv;
                    t = t1 * root32;
                    d3210_ = t * f321 * g310;
                    d3222_ = t * f322 * g322;
                    t1 = t1 * aonv;
                    t = 2.0 * t1 * root44;
                    d4410_ = t * f441 * g410;
                    d4422_ = t * f442 * g422;
                    t1 = t1 * aonv;
                    t = t1 * root52;
                    d5220_ = t * f522 * g520;
                    d5232_ = t * f523 * g532;
                    t = 2.0 * t1 * root54;
                    d5421_ = t * f542 * g521;
                    d5433_ = t * f543 * g533;
                    xlamo_ = fmod2pi(mo_ + nodeo_ + nodeo_ - theta - theta);
                    xfact_ = mdot_ + dmdt_ + 2.0 * (nodedot_ + dnodt_ - rptim) - no_unkozai_;
                    em = emo;
                    emsq = emsqo;
                }
                if (irez_ == 1) {
                    // Synchronous resonance.
                    const double g200 = 1.0 + emsq * (-2.5 + 0.8125 * emsq);
                    const double g310 = 1.0 + 2.0 * emsq;
                    const double g300 = 1.0 + emsq * (-6.0 + 6.60937 * emsq);
                    const double f220 = 0.75 * (1.0 + cosim) * (1.0 + cosim);
                    const double f311 =
                        0.9375 * sinim * sinim * (1.0 + 3.0 * cosim) - 0.75 * (1.0 + cosim);
                    double f330 = 1.0 + cosim;
                    f330 = 1.875 * f330 * f330 * f330;
                    del1_ = 3.0 * nm * nm * aonv * aonv;
                    del2_ = 2.0 * del1_ * f220 * g200 * q22;
                    del3_ = 3.0 * del1_ * f330 * g300 * q33 * aonv;
                    del1_ = del1_ * f311 * g310 * q31 * aonv;
                    xlamo_ = fmod2pi(mo_ + nodeo_ + argpo_ - theta);
                    xfact_ = mdot_ + xpidot - rptim + dmdt_ + domdt_ + dnodt_ - no_unkozai_;
                }
            }
            (void)em;
            (void)inclm;
            (void)nm;
        }
    }

    if (isimp_ != 1) {
        const double cc1sq = cc1_ * cc1_;
        d2_ = 4.0 * ao * tsi * cc1sq;
        const double temp = d2_ * tsi * cc1_ / 3.0;
        d3_ = (17.0 * ao + sfour) * temp;
        d4_ = 0.5 * temp * ao * tsi * (221.0 * ao + 31.0 * sfour) * cc1_;
        t3cof_ = d2_ + 2.0 * cc1sq;
        t4cof_ = 0.25 * (3.0 * d3_ + cc1_ * (12.0 * d2_ + 10.0 * cc1sq));
        t5cof_ = 0.2 * (3.0 * d4_ + 12.0 * cc1_ * d3_ + 6.0 * d2_ * d2_ +
                        15.0 * cc1sq * (2.0 * d2_ + cc1sq));
    }
}

void Sgp4::dpper(double t, bool init, double& ep, double& inclp, double& nodep, double& argpp,
                 double& mp) const noexcept {
    constexpr double zns = 1.19459e-5, zes = 0.01675, znl = 1.5835218e-4, zel = 0.05490;
    double zm = init ? zmos_ : zmos_ + zns * t;
    double zf = zm + 2.0 * zes * std::sin(zm);
    double sinzf = std::sin(zf);
    double f2 = 0.5 * sinzf * sinzf - 0.25;
    double f3 = -0.5 * sinzf * std::cos(zf);
    const double ses = se2_ * f2 + se3_ * f3;
    const double sis = si2_ * f2 + si3_ * f3;
    const double sls = sl2_ * f2 + sl3_ * f3 + sl4_ * sinzf;
    const double sghs = sgh2_ * f2 + sgh3_ * f3 + sgh4_ * sinzf;
    const double shs = sh2_ * f2 + sh3_ * f3;
    zm = init ? zmol_ : zmol_ + znl * t;
    zf = zm + 2.0 * zel * std::sin(zm);
    sinzf = std::sin(zf);
    f2 = 0.5 * sinzf * sinzf - 0.25;
    f3 = -0.5 * sinzf * std::cos(zf);
    const double sel = ee2_ * f2 + e3_ * f3;
    const double sil = xi2_ * f2 + xi3_ * f3;
    const double sll = xl2_ * f2 + xl3_ * f3 + xl4_ * sinzf;
    const double sghl = xgh2_ * f2 + xgh3_ * f3 + xgh4_ * sinzf;
    const double shll = xh2_ * f2 + xh3_ * f3;
    double pe = ses + sel;
    double pinc = sis + sil;
    double pl = sls + sll;
    double pgh = sghs + sghl;
    double ph = shs + shll;
    if (init) {
        return;
    }
    pe -= peo_;
    pinc -= pinco_;
    pl -= plo_;
    pgh -= pgho_;
    ph -= pho_;
    inclp += pinc;
    ep += pe;
    const double sinip = std::sin(inclp);
    const double cosip = std::cos(inclp);
    if (inclp >= 0.2) {
        ph = ph / sinip;
        pgh = pgh - cosip * ph;
        argpp += pgh;
        nodep += ph;
        mp += pl;
    } else {
        // Lyddane's modification for low inclinations.
        const double sinop = std::sin(nodep);
        const double cosop = std::cos(nodep);
        double alfdp = sinip * sinop;
        double betdp = sinip * cosop;
        const double dalf = ph * cosop + pinc * cosip * sinop;
        const double dbet = -ph * sinop + pinc * cosip * cosop;
        alfdp += dalf;
        betdp += dbet;
        nodep = fmod2pi(nodep);
        const double xls = mp + argpp + pl + pgh + (cosip - pinc * sinip) * nodep;
        const double xnoh = nodep;
        nodep = std::atan2(alfdp, betdp);
        if (std::abs(xnoh - nodep) > pi) {
            if (nodep < xnoh) {
                nodep += twopi;
            } else {
                nodep -= twopi;
            }
        }
        mp += pl;
        argpp = xls - mp - cosip * nodep;
    }
}

void Sgp4::dspace(double t, double tc, double& em, double& argpm, double& inclm, double& mm,
                  double& nodem, double& dndt, double& nm) const noexcept {
    constexpr double fasx2 = 0.13130908, fasx4 = 2.8843198, fasx6 = 0.37448087;
    constexpr double g22 = 5.7686396, g32 = 0.95240898, g44 = 1.8014998, g52 = 1.0508330;
    constexpr double g54 = 4.4108898, rptim = 4.37526908801129966e-3;
    constexpr double stepp = 720.0, stepn = -720.0, step2 = 259200.0;
    dndt = 0.0;
    const double theta = fmod2pi(gsto_ + tc * rptim);
    em += dedt_ * t;
    inclm += didt_ * t;
    argpm += domdt_ * t;
    nodem += dnodt_ * t;
    mm += dmdt_ * t;
    if (irez_ == 0) {
        return;
    }
    // The resonance terms, integrated from the epoch in steps of half a day: from the start
    // every time, so that the result does not depend on the times asked before.
    double atime = 0.0, xli = xlamo_, xni = no_unkozai_;
    const double delt = t > 0.0 ? stepp : stepn;
    double xndt = 0.0, xldot = 0.0, xnddt = 0.0, ft = 0.0;
    for (;;) {
        if (irez_ != 2) {
            xndt = del1_ * std::sin(xli - fasx2) + del2_ * std::sin(2.0 * (xli - fasx4)) +
                   del3_ * std::sin(3.0 * (xli - fasx6));
            xldot = xni + xfact_;
            xnddt = del1_ * std::cos(xli - fasx2) + 2.0 * del2_ * std::cos(2.0 * (xli - fasx4)) +
                    3.0 * del3_ * std::cos(3.0 * (xli - fasx6));
            xnddt = xnddt * xldot;
        } else {
            const double xomi = argpo_ + argpdot_ * atime;
            const double x2omi = xomi + xomi;
            const double x2li = xli + xli;
            xndt = d2201_ * std::sin(x2omi + xli - g22) + d2211_ * std::sin(xli - g22) +
                   d3210_ * std::sin(xomi + xli - g32) + d3222_ * std::sin(-xomi + xli - g32) +
                   d4410_ * std::sin(x2omi + x2li - g44) + d4422_ * std::sin(x2li - g44) +
                   d5220_ * std::sin(xomi + xli - g52) + d5232_ * std::sin(-xomi + xli - g52) +
                   d5421_ * std::sin(xomi + x2li - g54) + d5433_ * std::sin(-xomi + x2li - g54);
            xldot = xni + xfact_;
            xnddt = d2201_ * std::cos(x2omi + xli - g22) + d2211_ * std::cos(xli - g22) +
                    d3210_ * std::cos(xomi + xli - g32) + d3222_ * std::cos(-xomi + xli - g32) +
                    d5220_ * std::cos(xomi + xli - g52) + d5232_ * std::cos(-xomi + xli - g52) +
                    2.0 * (d4410_ * std::cos(x2omi + x2li - g44) + d4422_ * std::cos(x2li - g44) +
                           d5421_ * std::cos(xomi + x2li - g54) +
                           d5433_ * std::cos(-xomi + x2li - g54));
            xnddt = xnddt * xldot;
        }
        if (std::abs(t - atime) >= stepp) {
            xli = xli + xldot * delt + xndt * step2;
            xni = xni + xndt * delt + xnddt * step2;
            atime = atime + delt;
        } else {
            ft = t - atime;
            break;
        }
    }
    nm = xni + xndt * ft + xnddt * ft * ft * 0.5;
    const double xl = xli + xldot * ft + xndt * ft * ft * 0.5;
    if (irez_ != 1) {
        mm = xl - 2.0 * nodem + 2.0 * theta;
    } else {
        mm = xl - nodem - argpm + theta;
    }
    dndt = nm - no_unkozai_;
    nm = no_unkozai_ + dndt;
}

Sgp4::State Sgp4::at(double t) const noexcept {
    constexpr double temp4 = 1.5e-12;
    const double vkmpersec = radiusearthkm * xke / 60.0;
    // Errors before the position is found leave it unknown.
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    State out{Vec3{nan, nan, nan}, Vec3{nan, nan, nan}, 0};
    const double xmdf = mo_ + mdot_ * t;
    const double argpdf = argpo_ + argpdot_ * t;
    const double nodedf = nodeo_ + nodedot_ * t;
    double argpm = argpdf;
    double mm = xmdf;
    const double t2 = t * t;
    double nodem = nodedf + nodecf_ * t2;
    double tempa = 1.0 - cc1_ * t;
    double tempe = bstar_ * cc4_ * t;
    double templ = t2cof_ * t2;
    if (isimp_ != 1) {
        const double delomg = omgcof_ * t;
        const double delmtemp = 1.0 + eta_ * std::cos(xmdf);
        const double delm = xmcof_ * (delmtemp * delmtemp * delmtemp - delmo_);
        const double temp = delomg + delm;
        mm = xmdf + temp;
        argpm = argpdf - temp;
        const double t3 = t2 * t;
        const double t4 = t3 * t;
        tempa = tempa - d2_ * t2 - d3_ * t3 - d4_ * t4;
        tempe = tempe + bstar_ * cc5_ * (std::sin(mm) - sinmao_);
        templ = templ + t3cof_ * t3 + t4 * (t4cof_ + t * t5cof_);
    }
    double nm = no_unkozai_;
    double em = ecco_;
    double inclm = inclo_;
    if (method_ == 'd') {
        double dndt = 0.0;
        dspace(t, t, em, argpm, inclm, mm, nodem, dndt, nm);
    }
    if (nm <= 0.0) {
        out.error = 2;
        return out;
    }
    const double am = std::pow(xke / nm, x2o3) * tempa * tempa;
    nm = xke / std::pow(am, 1.5);
    em = em - tempe;
    if (em >= 1.0 || em < -0.001) {
        out.error = 1;
        return out;
    }
    if (em < 1.0e-6) {
        em = 1.0e-6;
    }
    mm = mm + no_unkozai_ * templ;
    double xlm = mm + argpm + nodem;
    nodem = fmod2pi(nodem);
    argpm = fmod2pi(argpm);
    xlm = fmod2pi(xlm);
    mm = fmod2pi(xlm - argpm - nodem);

    double sinim = std::sin(inclm);
    double cosim = std::cos(inclm);
    double ep = em, xincp = inclm, argpp = argpm, nodep = nodem, mp = mm;
    double sinip = sinim, cosip = cosim;
    double aycof = aycof_, xlcof = xlcof_, con41 = con41_, x1mth2 = x1mth2_, x7thm1 = x7thm1_;
    if (method_ == 'd') {
        dpper(t, false, ep, xincp, nodep, argpp, mp);
        if (xincp < 0.0) {
            xincp = -xincp;
            nodep = nodep + pi;
            argpp = argpp - pi;
        }
        if (ep < 0.0 || ep > 1.0) {
            out.error = 3;
            return out;
        }
        sinip = std::sin(xincp);
        cosip = std::cos(xincp);
        aycof = -0.5 * j3oj2 * sinip;
        if (std::abs(cosip + 1.0) > 1.5e-12) {
            xlcof = -0.25 * j3oj2 * sinip * (3.0 + 5.0 * cosip) / (1.0 + cosip);
        } else {
            xlcof = -0.25 * j3oj2 * sinip * (3.0 + 5.0 * cosip) / temp4;
        }
    }
    // Long-period terms.
    const double axnl = ep * std::cos(argpp);
    double temp = 1.0 / (am * (1.0 - ep * ep));
    const double aynl = ep * std::sin(argpp) + temp * aycof;
    const double xl = mp + argpp + nodep + temp * xlcof * axnl;
    // Kepler's equation.
    const double u = fmod2pi(xl - nodep);
    double eo1 = u, tem5 = 9999.9, sineo1 = 0.0, coseo1 = 0.0;
    for (int ktr = 1; std::abs(tem5) >= 1.0e-12 && ktr <= 10; ++ktr) {
        sineo1 = std::sin(eo1);
        coseo1 = std::cos(eo1);
        tem5 = 1.0 - coseo1 * axnl - sineo1 * aynl;
        tem5 = (u - aynl * coseo1 + axnl * sineo1 - eo1) / tem5;
        if (std::abs(tem5) >= 0.95) {
            tem5 = tem5 > 0.0 ? 0.95 : -0.95;
        }
        eo1 = eo1 + tem5;
    }
    // Short-period terms.
    const double ecose = axnl * coseo1 + aynl * sineo1;
    const double esine = axnl * sineo1 - aynl * coseo1;
    const double el2 = axnl * axnl + aynl * aynl;
    const double pl = am * (1.0 - el2);
    if (pl < 0.0) {
        out.error = 4;
        return out;
    }
    const double rl = am * (1.0 - ecose);
    const double rdotl = std::sqrt(am) * esine / rl;
    const double rvdotl = std::sqrt(pl) / rl;
    const double betal = std::sqrt(1.0 - el2);
    temp = esine / (1.0 + betal);
    const double sinu = am / rl * (sineo1 - aynl - axnl * temp);
    const double cosu = am / rl * (coseo1 - axnl + aynl * temp);
    double su = std::atan2(sinu, cosu);
    const double sin2u = (cosu + cosu) * sinu;
    const double cos2u = 1.0 - 2.0 * sinu * sinu;
    temp = 1.0 / pl;
    const double temp1 = 0.5 * j2 * temp;
    const double temp2 = temp1 * temp;
    if (method_ == 'd') {
        const double cosisq = cosip * cosip;
        con41 = 3.0 * cosisq - 1.0;
        x1mth2 = 1.0 - cosisq;
        x7thm1 = 7.0 * cosisq - 1.0;
    }
    const double mrt = rl * (1.0 - 1.5 * temp2 * betal * con41) + 0.5 * temp1 * x1mth2 * cos2u;
    su = su - 0.25 * temp2 * x7thm1 * sin2u;
    const double xnode = nodep + 1.5 * temp2 * cosip * sin2u;
    const double xinc = xincp + 1.5 * temp2 * cosip * sinip * cos2u;
    const double mvt = rdotl - nm * temp1 * x1mth2 * sin2u / xke;
    const double rvdot = rvdotl + nm * temp1 * (x1mth2 * cos2u + 1.5 * con41) / xke;
    const double sinsu = std::sin(su), cossu = std::cos(su);
    const double snod = std::sin(xnode), cnod = std::cos(xnode);
    const double sini = std::sin(xinc), cosi = std::cos(xinc);
    const double xmx = -snod * cosi;
    const double xmy = cnod * cosi;
    const Vec3 uu{xmx * sinsu + cnod * cossu, xmy * sinsu + snod * cossu, sini * sinsu};
    const Vec3 vv{xmx * cossu - cnod * sinsu, xmy * cossu - snod * sinsu, sini * cossu};
    out.position = uu * (mrt * radiusearthkm * 1000.0);
    out.velocity = (uu * mvt + vv * rvdot) * (vkmpersec * 1000.0);
    if (mrt < 1.0) {
        out.error = 6;
    }
    return out;
}

} // namespace flukt
