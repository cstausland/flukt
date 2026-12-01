#include <flukt/core/error.hpp>
#include <flukt/frames/ephemeris.hpp>
#include <flukt/frames/jpl.hpp>
#include <flukt/math/mat3.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#if FLUKT_WITH_ERFA
#include <erfa.h>
#endif

namespace flukt {

namespace {

[[maybe_unused]] constexpr double au = 149597870700.0; // m (IAU 2012)
[[maybe_unused]] constexpr double day = 86400.0;       // s

#if FLUKT_WITH_ERFA
BodyState from_au(const double pv[2][3]) {
    return {Vec3{pv[0][0], pv[0][1], pv[0][2]} * au,
            Vec3{pv[1][0], pv[1][1], pv[1][2]} * (au / day)};
}

/// The frame bias: maps components in the mean equator and equinox of J2000.0 to the ICRF.
const Mat3& j2000_to_icrf() {
    static const Mat3 m = [] {
        double rb[3][3], rp[3][3], rbp[3][3];
        eraBp06(2451545.0, 0.0, rb, rp, rbp);
        // rb maps GCRS (ICRF axes) to the mean J2000 frame; its transpose maps back.
        return Mat3{rb[0][0], rb[1][0], rb[2][0], rb[0][1], rb[1][1],
                    rb[2][1], rb[0][2], rb[1][2], rb[2][2]};
    }();
    return m;
}

/// The state of a body relative to the Sun.
BodyState heliocentric(const BodyData& body, const JulianDate& tt) {
    const std::string_view name = body.name;
    if (name == "sun") {
        return {};
    }
    double pvh[2][3], pvb[2][3];
    if (name == "earth" || name == "moon") {
        eraEpv00(tt.day, tt.fraction, pvh, pvb);
        BodyState earth = from_au(pvh);
        if (name == "earth") {
            return earth;
        }
        double pv[2][3];
        eraMoon98(tt.day, tt.fraction, pv);
        const BodyState moon = from_au(pv);
        return {earth.position + moon.position, earth.velocity + moon.velocity};
    }
    int planet = 0;
    if (name == "mercury") {
        planet = 1;
    } else if (name == "venus") {
        planet = 2;
    } else if (name == "mars") {
        planet = 4;
    } else if (name == "jupiter") {
        planet = 5;
    } else if (name == "saturn") {
        planet = 6;
    } else if (name == "uranus") {
        planet = 7;
    } else if (name == "neptune") {
        planet = 8;
    } else {
        throw Error("there is no ephemeris for \"" + std::string(name) + "\"");
    }
    double pv[2][3];
    eraPlan94(tt.day, tt.fraction, planet, pv);
    const BodyState s = from_au(pv);
    const Mat3& b = j2000_to_icrf();
    return {b * s.position, b * s.velocity};
}
#endif

} // namespace

Mat3 icrf_from_j2000() noexcept {
#if FLUKT_WITH_ERFA
    return j2000_to_icrf();
#else
    return Mat3::identity();
#endif
}

bool has_ephemerides() noexcept {
#if FLUKT_WITH_ERFA
    return true;
#else
    return false;
#endif
}

BodyState ephemeris_state(const BodyData& body, const BodyData& center, const JulianDate& tt) {
#if FLUKT_WITH_ERFA
    // The Moon relative to the Earth directly, without the Earth's heliocentric position.
    if (body.name == "moon" && center.name == "earth") {
        double pv[2][3];
        eraMoon98(tt.day, tt.fraction, pv);
        return from_au(pv);
    }
    if (body.name == "earth" && center.name == "moon") {
        double pv[2][3];
        eraMoon98(tt.day, tt.fraction, pv);
        const BodyState moon = from_au(pv);
        return {moon.position * -1.0, moon.velocity * -1.0};
    }
    const BodyState b = heliocentric(body, tt);
    const BodyState c = heliocentric(center, tt);
    return {b.position - c.position, b.velocity - c.velocity};
#else
    (void)body;
    (void)center;
    (void)tt;
    throw Error("ephemerides need ERFA, which this build of Flukt does not have");
#endif
}

namespace {

class AnalyticEphemeris final : public Ephemeris {
public:
    BodyState state(const BodyData& body, const BodyData& center,
                    const JulianDate& tdb) const override {
        return ephemeris_state(body, center, tdb);
    }
    std::string description() const override { return "ERFA's analytic ephemerides"; }
};

class FileEphemeris final : public Ephemeris {
public:
    explicit FileEphemeris(std::shared_ptr<const JplEphemeris> file) : file_(std::move(file)) {}

    BodyState state(const BodyData& body, const BodyData& center,
                    const JulianDate& tdb) const override {
        const double et = ((tdb.day - 2451545.0) + tdb.fraction) * 86400.0;
        double s[6];
        file_->state(id(body), id(center), et, s);
        return {Vec3{s[0], s[1], s[2]} * 1000.0, Vec3{s[3], s[4], s[5]} * 1000.0};
    }
    std::string description() const override { return "the JPL file '" + file_->name() + "'"; }

private:
    /// The body's NAIF id, or that of its system's barycentre if the file lacks the body.
    int id(const BodyData& body) const {
        const int id = body.naif_id;
        if (!file_->has(id) && id > 100 && id % 100 == 99 && file_->has(id / 100)) {
            return id / 100;
        }
        return id;
    }

    std::shared_ptr<const JplEphemeris> file_;
};

} // namespace

std::shared_ptr<const Ephemeris> analytic_ephemeris() {
    if (!has_ephemerides()) {
        return nullptr;
    }
    static const auto erfa = std::make_shared<const AnalyticEphemeris>();
    return erfa;
}

std::shared_ptr<const Ephemeris> jpl_ephemeris(std::shared_ptr<const JplEphemeris> file) {
    return std::make_shared<const FileEphemeris>(std::move(file));
}

EphemerisTrack::EphemerisTrack(std::shared_ptr<const Ephemeris> ephemeris, const BodyData& body,
                               const BodyData& center, const Epoch& epoch, double interval)
    : ephemeris_(std::move(ephemeris)), body_(&body), center_(&center), epoch_(epoch),
      interval_(interval) {
    if (!ephemeris_) {
        throw Error("there are no ephemerides: this build of Flukt has no ERFA, so give a JPL "
                    "file in run.ephemerides");
    }
    // Fails here, at setup, if the ephemeris lacks the bodies or the epoch.
    (void)ephemeris_->state(body, center, tdb(0.0));
}

JulianDate EphemerisTrack::tdb(double t) const {
    if (!has_time_scales()) {
        return epoch_.tt.plus_seconds(t);
    }
    return from_tai(epoch_.tai.plus_seconds(t), TimeScale::tdb);
}

Vec3 EphemerisTrack::position(double t, std::span<double> memory,
                              std::string* error) const noexcept {
    double local[memory_doubles] = {};
    double* m = memory.size() >= memory_doubles ? memory.data() : local;
    const double h = interval_;
    const double k = std::floor(t / h);
    if (!(m[0] == 1.0 && m[1] == k)) {
        auto store = [&](double index, double* out) {
            BodyState s;
            try {
                s = ephemeris_->state(*body_, *center_, tdb(index * h));
            } catch (const std::exception& e) {
                const double nan = std::numeric_limits<double>::quiet_NaN();
                s = {Vec3{nan, nan, nan}, Vec3{nan, nan, nan}};
                if (error != nullptr && error->empty()) {
                    *error = e.what();
                }
            }
            s.position.store(out);
            s.velocity.store(out + 3);
        };
        if (m[0] == 1.0 && m[1] + 1.0 == k) {
            std::copy(m + 8, m + 14, m + 2);
            store(k + 1.0, m + 8);
        } else {
            store(k, m + 2);
            store(k + 1.0, m + 8);
        }
        m[1] = k;
        m[0] = 1.0;
    }
    // Cubic Hermite interpolation between the two points.
    const double s = (t - k * h) / h;
    const double s2 = s * s, s3 = s2 * s;
    const double h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s;
    const double h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
    return Vec3::load(m + 2) * h00 + Vec3::load(m + 5) * (h10 * h) + Vec3::load(m + 8) * h01 +
           Vec3::load(m + 11) * (h11 * h);
}

} // namespace flukt
