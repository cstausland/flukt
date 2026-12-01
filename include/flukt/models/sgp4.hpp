#pragma once

// SGP4 and its deep-space part SDP4: the analytic theory of the orbits that two-line element
// sets (TLEs) describe, as Vallado, Crawford, Hujsak and Kelso revised it (AIAA 2006-6753), in
// its "improved" mode, with the WGS-72 constants that TLEs are made with.

#include <flukt/math/vec3.hpp>

#include <string>
#include <string_view>

namespace flukt {

struct Epoch;
struct FrameSetup;

/// The sidereal time of IAU 1982 (GMST, rad, in [0, 2 pi)), at the Julian date of UT1
/// `jd_ut1 + fraction`: the angle by which TEME is turned from the pseudo-Earth-fixed frame.
/// `rate`, if given, receives its rate in rad per second of UT1.
double gmst1982(double jd_ut1, double fraction = 0.0, double* rate = nullptr) noexcept;

/// Turns a position and velocity from TEME into the Earth-fixed frame of a simulation at its
/// time t: by the sidereal time of 1982 at UT1 into the pseudo-Earth-fixed frame, then by polar
/// motion as the simulation's Earth orientation has it. The velocity becomes relative to the
/// Earth. Needs the Earth as the central body, with an epoch.
void teme_to_fixed(const FrameSetup& f, double t, Vec3& position, Vec3& velocity) noexcept;

/// An orbit from a two-line element set, propagated by SGP4/SDP4.
class Sgp4 {
public:
    /// Reads the two lines of a TLE. Throws flukt::Error with an explanation if they are not
    /// valid. Errors of the propagation, even at the epoch, are at()'s.
    Sgp4(std::string_view line1, std::string_view line2);

    /// Position (m) and velocity (m/s) in TEME, `minutes` after the TLE's epoch; `error` is
    /// SGP4's error code (0 for none: 1 eccentricity out of range, 2 mean motion below zero,
    /// 3 perturbed eccentricity out of range, 4 semi-latus rectum below zero, 6 decayed).
    struct State {
        Vec3 position, velocity;
        int error = 0;
    };
    State at(double minutes) const noexcept;

    /// The TLE's epoch as a Julian date of UTC (whole day and fraction).
    double epoch_day() const noexcept { return jd_; }
    double epoch_fraction() const noexcept { return jd_fraction_; }
    int satellite_number() const noexcept { return satnum_; }
    /// True when the orbit's period is 225 minutes or more (the deep-space theory, SDP4).
    bool deep_space() const noexcept { return method_ == 'd'; }

    /// Seconds from the TLE's epoch to `epoch`: in TAI, where the build has the time scales,
    /// so that leap seconds between them count.
    double seconds_until(const Epoch& epoch) const;

    /// A description of an SGP4 error code.
    static std::string error_text(int error);

private:
    void init();
    void dpper(double t, bool init, double& ep, double& inclp, double& nodep, double& argpp,
               double& mp) const noexcept;
    void dspace(double t, double tc, double& em, double& argpm, double& inclm, double& mm,
                double& nodem, double& dndt, double& nm) const noexcept;

    int satnum_ = 0;
    double jd_ = 0.0, jd_fraction_ = 0.0;
    double epoch_ = 0.0; ///< Days since 1949 December 31 00:00 UT.
    double bstar_ = 0.0, ecco_ = 0.0, argpo_ = 0.0, inclo_ = 0.0, mo_ = 0.0, no_kozai_ = 0.0;
    double nodeo_ = 0.0;

    // Set up by init.
    char method_ = 'n';
    int isimp_ = 0, irez_ = 0;
    double no_unkozai_ = 0.0, aycof_ = 0.0, con41_ = 0.0, cc1_ = 0.0, cc4_ = 0.0, cc5_ = 0.0;
    double d2_ = 0.0, d3_ = 0.0, d4_ = 0.0, delmo_ = 0.0, eta_ = 0.0, argpdot_ = 0.0;
    double omgcof_ = 0.0, sinmao_ = 0.0, t2cof_ = 0.0, t3cof_ = 0.0, t4cof_ = 0.0, t5cof_ = 0.0;
    double x1mth2_ = 0.0, x7thm1_ = 0.0, mdot_ = 0.0, nodedot_ = 0.0, xlcof_ = 0.0;
    double xmcof_ = 0.0, nodecf_ = 0.0, gsto_ = 0.0;
    // The deep-space terms.
    double d2201_ = 0.0, d2211_ = 0.0, d3210_ = 0.0, d3222_ = 0.0, d4410_ = 0.0, d4422_ = 0.0;
    double d5220_ = 0.0, d5232_ = 0.0, d5421_ = 0.0, d5433_ = 0.0, dedt_ = 0.0, del1_ = 0.0;
    double del2_ = 0.0, del3_ = 0.0, didt_ = 0.0, dmdt_ = 0.0, dnodt_ = 0.0, domdt_ = 0.0;
    double e3_ = 0.0, ee2_ = 0.0, peo_ = 0.0, pgho_ = 0.0, pho_ = 0.0, pinco_ = 0.0, plo_ = 0.0;
    double se2_ = 0.0, se3_ = 0.0, sgh2_ = 0.0, sgh3_ = 0.0, sgh4_ = 0.0, sh2_ = 0.0, sh3_ = 0.0;
    double si2_ = 0.0, si3_ = 0.0, sl2_ = 0.0, sl3_ = 0.0, sl4_ = 0.0, xfact_ = 0.0;
    double xgh2_ = 0.0, xgh3_ = 0.0, xgh4_ = 0.0, xh2_ = 0.0, xh3_ = 0.0, xi2_ = 0.0, xi3_ = 0.0;
    double xl2_ = 0.0, xl3_ = 0.0, xl4_ = 0.0, xlamo_ = 0.0, zmol_ = 0.0, zmos_ = 0.0;
};

} // namespace flukt
