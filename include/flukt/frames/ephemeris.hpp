#pragma once

// Positions of the Sun, the Moon and the planets: from a JPL ephemeris file (jpl.hpp), or from
// the approximate analytic ephemerides in ERFA: eraEpv00 for the Earth (VSOP2000, a few km),
// eraMoon98 for the Moon (Meeus/ELP, 6 km RMS, 32 km at worst) and eraPlan94 for the planets
// (Simon et al. 1994: up to 7 arcseconds in direction for Venus, 26 for Mars and 78 for Jupiter,
// which is some 4000, 30000 and 300000 km). Against JPL's DE440 the tests found 2 to 5 km for
// the Sun and the Moon, and up to 19000 km for Mars and 93000 km for Jupiter.

#include <flukt/frames/bodies.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/vec3.hpp>
#include <flukt/time/time.hpp>

#include <memory>
#include <span>
#include <string>

namespace flukt {

class JplEphemeris;

/// The frame bias: maps components in the mean equator and equinox of J2000.0 (EME2000, often
/// just "J2000") to the ICRF axes. They differ by about 23 milliarcseconds. Without ERFA, the
/// identity.
Mat3 icrf_from_j2000() noexcept;

/// True if this build has ephemerides (ERFA).
bool has_ephemerides() noexcept;

/// Position (m) and velocity (m/s) of one body relative to another, along the ICRF axes.
struct BodyState {
    Vec3 position;
    Vec3 velocity;
};

/// The state of `body` relative to `center` from ERFA's ephemerides, at a date in TT used as
/// TDB (they differ by less than 1.7 ms). Throws flukt::Error without ERFA or for a body
/// without an ephemeris.
BodyState ephemeris_state(const BodyData& body, const BodyData& center, const JulianDate& tt);

/// Where the positions of the Sun, the Moon and the planets come from.
class Ephemeris {
public:
    virtual ~Ephemeris() = default;
    /// The state of `body` relative to `center` at a date in TDB. Throws flukt::Error if the
    /// ephemeris lacks a body or does not cover the date.
    virtual BodyState state(const BodyData& body, const BodyData& center,
                            const JulianDate& tdb) const = 0;
    /// A short description for messages, such as "ERFA" or "the JPL file 'de440s.bsp'".
    virtual std::string description() const = 0;
};

/// ERFA's analytic ephemerides, or null in a build without ERFA.
std::shared_ptr<const Ephemeris> analytic_ephemeris();

/// The positions in a JPL file. A planet that the file has only as the barycentre of its system
/// (in DE440 Mars and the planets beyond it) is taken at that barycentre.
std::shared_ptr<const Ephemeris> jpl_ephemeris(std::shared_ptr<const JplEphemeris> file);

/// A body's position relative to the central body over a run: computed exactly at points
/// `interval` seconds apart, at their TDB dates, and interpolated in between (cubic Hermite,
/// from positions and velocities). Immutable; the points of the current interval are kept in
/// per-run memory.
class EphemerisTrack {
public:
    static constexpr int memory_doubles = 14;

    /// Throws flukt::Error if the ephemeris lacks the bodies or does not cover the epoch.
    EphemerisTrack(std::shared_ptr<const Ephemeris> ephemeris, const BodyData& body,
                   const BodyData& center, const Epoch& epoch, double interval = 3600.0);

    /// The position at simulation time t, along the ICRF axes. `memory` holds memory_doubles
    /// doubles (zero at first), or is null (slower). If the ephemeris fails (a date it does not
    /// cover), the position is not a number and `error`, if given and empty, says why.
    Vec3 position(double t, std::span<double> memory, std::string* error = nullptr) const noexcept;

    const BodyData& body() const noexcept { return *body_; }

private:
    /// The TDB date at simulation time t.
    JulianDate tdb(double t) const;

    std::shared_ptr<const Ephemeris> ephemeris_;
    const BodyData* body_;
    const BodyData* center_;
    Epoch epoch_;
    double interval_;
};

} // namespace flukt
