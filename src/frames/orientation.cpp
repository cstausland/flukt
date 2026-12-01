#include <flukt/core/error.hpp>
#include <flukt/frames/earth.hpp>
#include <flukt/frames/orientation.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#if FLUKT_WITH_ERFA
#include <erfa.h>
#endif

namespace flukt {

namespace {

// R3(angle)^T = cos(angle) p + sin(angle) q + z.
constexpr Mat3 rot_p{1, 0, 0, 0, 1, 0, 0, 0, 0};
constexpr Mat3 rot_q{0, -1, 0, 1, 0, 0, 0, 0, 0};
constexpr Mat3 rot_z{0, 0, 0, 0, 0, 0, 0, 0, 1};

/// The rotation vector of a rotation matrix close to the identity: R = exp([v x]).
Vec3 rotation_vector(const Mat3& r) noexcept {
    const Vec3 s{0.5 * (r(2, 1) - r(1, 2)), 0.5 * (r(0, 2) - r(2, 0)), 0.5 * (r(1, 0) - r(0, 1))};
    const double sine = norm(s);
    if (sine < 1e-300) {
        return {};
    }
    // The angle is far below a radian here, where asin is accurate.
    return s * (std::asin(std::min(sine, 1.0)) / sine);
}

/// exp([v x]): the rotation by |v| about v (Rodrigues).
Mat3 rotation_matrix(const Vec3& v) noexcept {
    const double a2 = norm2(v);
    double f, g; // sin(a)/a and (1 - cos(a))/a^2
    if (a2 < 1e-8) {
        f = 1.0 - a2 / 6.0 * (1.0 - a2 / 20.0);
        g = 0.5 - a2 / 24.0 * (1.0 - a2 / 30.0);
    } else {
        const double a = std::sqrt(a2);
        f = std::sin(a) / a;
        g = (1.0 - std::cos(a)) / a2;
    }
    // I + f [v x] + g [v x]^2, with [v x]^2 = v v^T - |v|^2 I.
    const double d = 1.0 - g * a2;
    return {d + g * v.x * v.x,       g * v.x * v.y - f * v.z, g * v.x * v.z + f * v.y,
            g * v.y * v.x + f * v.z, d + g * v.y * v.y,       g * v.y * v.z - f * v.x,
            g * v.z * v.x - f * v.y, g * v.z * v.y + f * v.x, d + g * v.z * v.z};
}

/// m * R3(angle)^T, from the cosine and sine of the angle: only the first two columns change.
Mat3 times_spin(const Mat3& m, double c, double s) noexcept {
    Mat3 out = m;
    for (int i = 0; i < 3; ++i) {
        out(i, 0) = m(i, 0) * c + m(i, 1) * s;
        out(i, 1) = m(i, 1) * c - m(i, 0) * s;
    }
    return out;
}

#if FLUKT_WITH_ERFA
Mat3 from_erfa(const double r[3][3]) noexcept {
    return {r[0][0], r[0][1], r[0][2], r[1][0], r[1][1], r[1][2], r[2][0], r[2][1], r[2][2]};
}
#endif

// Layout of the full mode's memory: a flag, the index k of the interval, the exact parts N and W
// at the four points k-1 .. k+2, and the rotation vectors between neighbouring points.
constexpr int m_valid = 0, m_k = 1, m_points = 2, m_point_size = 18, m_logs_n = 74, m_logs_w = 83;

/// A rotation that is small over one interval, interpolated as a rotation vector u(s) with a
/// cubic that passes through the points and has Catmull-Rom tangents: continuous in angle and
/// angular velocity. `logs` are the rotation vectors from point k-1 to k, k to k+1 and k+1 to
/// k+2, and s in [0, 1) is the position in the interval from k to k+1, of length h.
struct SmallRotation {
    Vec3 u, rate, acceleration;
};

SmallRotation interpolate(const double* logs, double s, double h) noexcept {
    const Vec3 l0 = Vec3::load(logs), l1 = Vec3::load(logs + 3), l2 = Vec3::load(logs + 6);
    const Vec3 m0 = (l0 + l1) * 0.5; // tangents, times h
    const Vec3 m1 = (l1 + l2) * 0.5;
    const double s2 = s * s, s3 = s2 * s;
    SmallRotation r;
    r.u = m0 * (s3 - 2 * s2 + s) + l1 * (-2 * s3 + 3 * s2) + m1 * (s3 - s2);
    const Vec3 du =
        (m0 * (3 * s2 - 4 * s + 1) + l1 * (-6 * s2 + 6 * s) + m1 * (3 * s2 - 2 * s)) / h;
    const Vec3 ddu = (m0 * (6 * s - 4) + l1 * (-12 * s + 6) + m1 * (6 * s - 2)) / (h * h);
    // The angular velocity of exp([u x]) is J(u) du, with J(u) = I + [u x] / 2 to the order
    // that matters for |u| below 1e-6.
    r.rate = du + cross(r.u, du) * 0.5;
    r.acceleration = ddu + cross(r.u, ddu) * 0.5;
    return r;
}

} // namespace

std::string_view to_string(OrientationMode mode) noexcept {
    switch (mode) {
    case OrientationMode::simple:
        return "simple";
    case OrientationMode::frozen:
        return "frozen";
    case OrientationMode::full:
        return "full";
    }
    return "?";
}

// ---------------------------------------------------------------------------------------------
// Smooth interpolation of the data

void BodyOrientation::Series::prepare(const std::vector<double>* given) {
    const std::size_t n = t.size();
    if (n == 0) {
        slope.assign(1, given != nullptr && !given->empty() ? (*given)[0] : 0.0);
        return;
    }
    if (given != nullptr && given->size() == n) {
        slope = *given;
        bool complete = true;
        for (double s : slope) {
            complete = complete && std::isfinite(s);
        }
        if (complete) {
            return;
        }
    } else {
        slope.assign(n, std::numeric_limits<double>::quiet_NaN());
    }
    // Where no slope is given: from the neighbouring values.
    if (n == 1) {
        if (!std::isfinite(slope[0])) {
            slope[0] = 0.0;
        }
        return;
    }
    std::vector<double> d(n - 1);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        d[i] = (v[i + 1] - v[i]) / (t[i + 1] - t[i]);
    }
    if (!std::isfinite(slope[0])) {
        slope[0] = d[0];
    }
    if (!std::isfinite(slope[n - 1])) {
        slope[n - 1] = d[n - 2];
    }
    // Three-point slopes, weighted for uneven spacing: exact for a parabola.
    for (std::size_t i = 1; i + 1 < n; ++i) {
        if (std::isfinite(slope[i])) {
            continue;
        }
        const double h0 = t[i] - t[i - 1];
        const double h1 = t[i + 1] - t[i];
        slope[i] = (h1 * d[i - 1] + h0 * d[i]) / (h0 + h1);
    }
}

void BodyOrientation::Series::at(double time, double& value, double& rate,
                                 double& acceleration) const noexcept {
    acceleration = 0.0;
    if (t.empty()) {
        rate = slope.empty() ? 0.0 : slope[0];
        value = (v.empty() ? 0.0 : v[0]) + rate * time;
        return;
    }
    if (time <= t.front()) {
        rate = slope.front();
        value = v.front() + rate * (time - t.front());
        return;
    }
    if (time >= t.back()) {
        rate = slope.back();
        value = v.back() + rate * (time - t.back());
        return;
    }
    const auto it = std::upper_bound(t.begin(), t.end(), time);
    const std::size_t i = static_cast<std::size_t>(it - t.begin()) - 1;
    const double h = t[i + 1] - t[i];
    const double u = (time - t[i]) / h;
    const double p0 = v[i], p1 = v[i + 1];
    const double m0 = slope[i] * h, m1 = slope[i + 1] * h;
    const double u2 = u * u, u3 = u2 * u;
    // Cubic Hermite interpolation.
    value = (2 * u3 - 3 * u2 + 1) * p0 + (u3 - 2 * u2 + u) * m0 + (-2 * u3 + 3 * u2) * p1 +
            (u3 - u2) * m1;
    rate = ((6 * u2 - 6 * u) * p0 + (3 * u2 - 4 * u + 1) * m0 + (-6 * u2 + 6 * u) * p1 +
            (3 * u2 - 2 * u) * m1) /
           h;
    acceleration =
        ((12 * u - 6) * p0 + (6 * u - 4) * m0 + (-12 * u + 6) * p1 + (6 * u - 2) * m1) / (h * h);
}

double BodyOrientation::Series::at(double time) const noexcept {
    double value, rate, acceleration;
    at(time, value, rate, acceleration);
    return value;
}

// ---------------------------------------------------------------------------------------------

BodyOrientation::BodyOrientation(const Settings& s, const std::optional<Epoch>& epoch,
                                 double rotation_rate, const BodyData* iau)
    : mode_(s.mode), iau_(iau), interval_(s.interval), rate_(rotation_rate), angle0_(0.0) {
    const EarthOrientationData& d = s.data;
    const bool any_data = !d.ut1_minus_utc.empty() || !d.lod.empty() || !d.x.empty() ||
                          !d.y.empty() || !d.dx.empty() || !d.dy.empty() || !d.mjd.empty();
    if (iau_ != nullptr && any_data) {
        throw Error("Earth orientation data apply only to the Earth");
    }
    if (mode_ != OrientationMode::simple) {
        if (!epoch) {
            throw Error("the \"" + std::string(to_string(mode_)) + "\" orientation needs an epoch");
        }
        if (iau_ == nullptr && !has_time_scales()) {
            throw Error("the \"" + std::string(to_string(mode_)) +
                        "\" Earth orientation needs ERFA, which this build of Flukt does not "
                        "have; use \"simple\"");
        }
    }
    if (any_data && !epoch) {
        throw Error("Earth orientation data need an epoch");
    }
    if (mode_ == OrientationMode::full && !(interval_ > 0.0 && interval_ <= 86400.0)) {
        throw Error("the interval must be more than 0 and at most 86400 s");
    }
    has_epoch_ = epoch.has_value();
    polar_motion_ = !d.x.empty() || !d.y.empty();
    if (has_epoch_) {
        tt0_ = epoch->tt;
        if (has_time_scales()) {
            tdb_minus_tt_ = from_tai(epoch->tai, TimeScale::tdb).seconds_since(epoch->tt);
        }
    }
    if (s.file) {
        if (iau_ == nullptr) {
            throw Error("the Earth's orientation comes from the IAU 2006/2000A model; an "
                        "orientation file applies to other bodies");
        }
        if (!has_epoch_) {
            throw Error("an orientation file needs an epoch");
        }
        file_ = s.file;
        file_frame_ = s.file_frame;
        file_from_fixed_ = s.file_from_fixed;
        // Fails here, at setup, if the file does not cover the epoch.
        double a[3], r[3], acc[3];
        s.file->angles(file_frame_, days_since_j2000(0.0) * 86400.0, a, r, acc);
    }

    // The data, along TAI seconds since the epoch. UT1 - TAI is interpolated rather than
    // UT1 - UTC, because it has no jumps at leap seconds.
    const bool table = !d.mjd.empty();
    const std::size_t rows = table ? d.mjd.size() : 1;
    auto check = [&](const std::vector<double>& q, const char* name) {
        if (!q.empty() && q.size() != rows) {
            throw Error(std::string("\"") + name + "\" has " + std::to_string(q.size()) +
                        (table ? " values but \"mjd\" has " + std::to_string(rows)
                               : " values; without \"mjd\" each quantity is one number"));
        }
    };
    check(d.ut1_minus_utc, "ut1_minus_utc");
    check(d.lod, "lod");
    check(d.x, "x");
    check(d.y, "y");
    check(d.dx, "dx");
    check(d.dy, "dy");
    std::vector<double> times;
    std::vector<double> leap(rows, 0.0);
    if (table) {
        if (rows < 2) {
            throw Error("a table of Earth orientation data needs at least two rows");
        }
        for (std::size_t i = 0; i + 1 < rows; ++i) {
            if (!(d.mjd[i + 1] > d.mjd[i])) {
                throw Error("the dates \"mjd\" must increase");
            }
        }
        const double epoch_mjd = epoch->utc.mjd();
        if (epoch_mjd < d.mjd.front() || epoch_mjd > d.mjd.back()) {
            throw Error("the Earth orientation data cover MJD " + std::to_string(d.mjd.front()) +
                        " to " + std::to_string(d.mjd.back()) + ", but the epoch is MJD " +
                        std::to_string(epoch_mjd));
        }
        for (std::size_t i = 0; i < rows; ++i) {
            const JulianDate utc{2400000.5, d.mjd[i]};
            leap[i] = has_time_scales() ? tai_minus_utc(utc) : 0.0;
            times.push_back(utc.plus_seconds(leap[i]).seconds_since(epoch->tai));
        }
    } else if (has_epoch_) {
        leap[0] = has_time_scales() ? tai_minus_utc(epoch->utc) : 0.0;
    }
    // Each quantity over the rows that have it (a file's predictions may lack some).
    auto series = [&](Series& out, const std::vector<double>& q, bool ut1) {
        out.t.clear();
        out.v.clear();
        std::vector<double> slopes;
        for (std::size_t i = 0; i < rows; ++i) {
            const double value = q.empty() ? 0.0 : q[i];
            if (!std::isfinite(value)) {
                continue;
            }
            if (table) {
                out.t.push_back(times[i]);
            }
            out.v.push_back(ut1 ? value - leap[i] : value);
            // UT1 - UTC changes by minus the excess length of day per day.
            if (ut1 && !d.lod.empty()) {
                slopes.push_back(-d.lod[i] / 86400.0);
            }
        }
        if (out.v.empty()) {
            throw Error("the Earth orientation data have no values of a quantity");
        }
        if (table && out.t.size() < 2) {
            out.t.clear();
        }
        out.prepare(slopes.empty() ? nullptr : &slopes);
    };
    series(ut1_, d.ut1_minus_utc, true);
    series(x_, d.x, false);
    series(y_, d.y, false);
    series(dx_, d.dx, false);
    series(dy_, d.dy, false);
    if (has_epoch_ && iau_ != nullptr) {
        // The prime meridian at the epoch, turning at its rate there.
        double rate = 0.0, acceleration = 0.0;
        iau_angle(0.0, angle0_, rate, acceleration);
        rate_ = rate;
    } else if (has_epoch_) {
        double acceleration = 0.0;
        ut1_.at(0.0, ut1_0_, ut1_rate0_, acceleration);
        // The Earth rotation angle at the epoch, from UT1.
        const JulianDate ut1 = epoch->tai.plus_seconds(ut1_0_);
        angle0_ = earth_rotation_angle(ut1.day, ut1.fraction);
    }

    spin_rate_ = rate_ * (1.0 + ut1_rate0_);
    Mat3 n = Mat3::identity(), w = Mat3::identity();
    if (mode_ == OrientationMode::frozen) {
        exact_parts(0.0, n, w);
    } else if (mode_ == OrientationMode::simple && has_epoch_ &&
               (iau_ != nullptr || has_time_scales())) {
        // The simple inertial frame follows the body's axis at the epoch.
        Mat3 w0;
        exact_parts(0.0, icrf_from_inertial_, w0);
    }
    a_ = n * rot_p * w;
    b_ = n * rot_q * w;
    d_ = n * rot_z * w;
    axis_ = n.column(2);
    start_ = at(0.0, {});
}

BodyOrientation::Values BodyOrientation::data_at(double t) const noexcept {
    Values out;
    ut1_.at(t, out.ut1_minus_tai, out.ut1_rate, out.ut1_acceleration);
    out.x = x_.at(t);
    out.y = y_.at(t);
    out.dx = dx_.at(t);
    out.dy = dy_.at(t);
    return out;
}

double BodyOrientation::rotation_angle(double t) const noexcept {
    if (mode_ != OrientationMode::full) {
        return angle0_ + spin_rate_ * t;
    }
    if (iau_ != nullptr) {
        double angle, rate, acceleration;
        iau_angle(t, angle, rate, acceleration);
        return angle;
    }
    return angle0_ + rate_ * (t + (ut1_.at(t) - ut1_0_));
}

double BodyOrientation::days_since_j2000(double t) const noexcept {
    return ((tt0_.day - 2451545.0) + tt0_.fraction) + (t + tdb_minus_tt_) / 86400.0;
}

void BodyOrientation::file_angles(double t, double angle[3], double rate[3],
                                  double acceleration[3]) const noexcept {
    try {
        file_->angles(file_frame_, days_since_j2000(t) * 86400.0, angle, rate, acceleration);
    } catch (...) {
        for (int k = 0; k < 3; ++k) {
            angle[k] = rate[k] = acceleration[k] = std::numeric_limits<double>::quiet_NaN();
        }
    }
}

void BodyOrientation::iau_angle(double t, double& angle, double& rate,
                                double& acceleration) const noexcept {
    if (file_) {
        // The file's third Euler angle is the prime meridian angle.
        double a[3], r[3], acc[3];
        file_angles(t, a, r, acc);
        angle = a[2];
        rate = r[2];
        acceleration = acc[2];
        return;
    }
    // W = pm0 + pm1 d + pm2 d^2 + sum pm_i sin(theta_i), theta_i = a + b T + c T^2, in degrees,
    // with d in days and T in Julian centuries of TDB since J2000.0.
    constexpr double deg = std::numbers::pi / 180.0;
    const IauRotation& r = iau_->rotation;
    const double d = days_since_j2000(t);
    const double tc = d / 36525.0;
    double w = r.pm[0] + r.pm[1] * d + r.pm[2] * d * d;
    double w1 = r.pm[1] + 2.0 * r.pm[2] * d; // degrees per day
    double w2 = 2.0 * r.pm[2];               // degrees per day^2
    for (std::size_t i = 0; i < r.pm_terms.size(); ++i) {
        const double amplitude = r.pm_terms[i];
        if (amplitude == 0.0) {
            continue;
        }
        const auto& ph = r.phases[i];
        const double theta = (ph[0] + ph[1] * tc + ph[2] * tc * tc) * deg;
        const double theta1 = (ph[1] + 2.0 * ph[2] * tc) / 36525.0 * deg; // rad per day
        const double theta2 = 2.0 * ph[2] / (36525.0 * 36525.0) * deg;
        const double s = std::sin(theta), c = std::cos(theta);
        w += amplitude * s;
        w1 += amplitude * c * theta1;
        w2 += amplitude * (c * theta2 - s * theta1 * theta1);
    }
    angle = w * deg;
    rate = w1 * deg / 86400.0;
    acceleration = w2 * deg / (86400.0 * 86400.0);
}

double BodyOrientation::ut1_minus_tai(double t) const noexcept {
    if (mode_ != OrientationMode::full) {
        return ut1_0_ + ut1_rate0_ * t;
    }
    return ut1_.at(t);
}

Mat3 BodyOrientation::polar_motion(double t) const noexcept {
#if FLUKT_WITH_ERFA
    if (file_ || iau_ != nullptr || mode_ == OrientationMode::simple || !has_epoch_) {
        return Mat3::identity();
    }
    const double at = mode_ == OrientationMode::frozen ? 0.0 : t;
    const JulianDate tt = tt0_.plus_seconds(at);
    const Values v = data_at(at);
    double rpom[3][3];
    eraPom00(v.x, v.y, eraSp00(tt.day, tt.fraction), rpom);
    return transpose(from_erfa(rpom));
#else
    (void)t;
    return Mat3::identity();
#endif
}

double BodyOrientation::ut1_rate(double t) const noexcept {
    if (mode_ != OrientationMode::full) {
        return ut1_rate0_;
    }
    double value = 0.0, rate = 0.0, acceleration = 0.0;
    ut1_.at(t, value, rate, acceleration);
    return rate;
}

void BodyOrientation::exact_parts(double t, Mat3& n, Mat3& w) const noexcept {
    if (file_) {
        // The rotation from the ICRF to the file's frame is R3(psi) R1(theta) R3(phi); the
        // first two give the pole, as R1(90 deg - dec) R3(90 deg + ra) do for the IAU model.
        double a[3], r[3], acc[3];
        file_angles(t, a, r, acc);
        n = transpose(frame_rotation_x(a[1]) * frame_rotation_z(a[0]));
        w = file_from_fixed_;
        return;
    }
    if (iau_ != nullptr) {
        // The body's equator from the pole's right ascension and declination: the frame turned
        // by R3(90 deg + ra), then R1(90 deg - dec), so that z is the pole and x the ascending
        // node of the body's equator on the ICRF equator.
        constexpr double deg = std::numbers::pi / 180.0;
        const IauRotation& r = iau_->rotation;
        const double tc = days_since_j2000(t) / 36525.0;
        double ra = r.ra[0] + r.ra[1] * tc + r.ra[2] * tc * tc;
        double dec = r.dec[0] + r.dec[1] * tc + r.dec[2] * tc * tc;
        for (std::size_t i = 0; i < r.phases.size(); ++i) {
            const auto& ph = r.phases[i];
            const double theta = (ph[0] + ph[1] * tc + ph[2] * tc * tc) * deg;
            if (i < r.ra_terms.size()) {
                ra += r.ra_terms[i] * std::sin(theta);
            }
            if (i < r.dec_terms.size()) {
                dec += r.dec_terms[i] * std::cos(theta);
            }
        }
        n = transpose(frame_rotation_x((90.0 - dec) * deg) * frame_rotation_z((90.0 + ra) * deg));
        w = Mat3::identity();
        return;
    }
#if FLUKT_WITH_ERFA
    const JulianDate tt = tt0_.plus_seconds(t);
    const Values v = data_at(t);
    double x = 0.0, y = 0.0, s = 0.0;
    eraXys06a(tt.day, tt.fraction, &x, &y, &s);
    double rc2i[3][3];
    eraC2ixys(x + v.dx, y + v.dy, s, rc2i);
    n = transpose(from_erfa(rc2i));
    double rpom[3][3];
    eraPom00(v.x, v.y, eraSp00(tt.day, tt.fraction), rpom);
    w = transpose(from_erfa(rpom));
#else
    (void)t;
    n = Mat3::identity();
    w = Mat3::identity();
#endif
}

void BodyOrientation::load_points(double k, double* m) const noexcept {
    auto point = [&](int j) {
        return m + m_points + m_point_size * j;
    };
    auto compute = [&](int j, double index) {
        Mat3 n, w;
        exact_parts(index * interval_, n, w);
        n.store(point(j));
        w.store(point(j) + 9);
    };
    const bool valid = m[m_valid] == 1.0;
    if (valid && m[m_k] + 1.0 == k) {
        std::copy(point(1), point(4), point(0));
        compute(3, k + 2.0);
    } else if (valid && m[m_k] - 1.0 == k) {
        std::copy_backward(point(0), point(3), point(4));
        compute(0, k - 1.0);
    } else {
        for (int j = 0; j < 4; ++j) {
            compute(j, k - 1.0 + j);
        }
    }
    for (int j = 0; j < 3; ++j) {
        rotation_vector(Mat3::load(point(j + 1)) * transpose(Mat3::load(point(j))))
            .store(m + m_logs_n + 3 * j);
        rotation_vector(Mat3::load(point(j + 1) + 9) * transpose(Mat3::load(point(j) + 9)))
            .store(m + m_logs_w + 3 * j);
    }
    m[m_k] = k;
    m[m_valid] = 1.0;
}

FrameMotion BodyOrientation::at(double t, std::span<double> memory) const noexcept {
    FrameMotion out;
    if (mode_ != OrientationMode::full) {
        const double angle = angle0_ + spin_rate_ * t;
        const double c = std::cos(angle), s = std::sin(angle);
        out.rotation_angle = angle;
        if (mode_ == OrientationMode::simple) {
            out.c_inertial_fixed = {c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0};
        } else {
            out.c_inertial_fixed = a_ * c + b_ * s + d_;
        }
        out.omega = axis_ * spin_rate_;
        return out;
    }

    // Full mode: the exact parts at the points around t, kept in memory, and a smooth rotation
    // from the point before t.
    double local[memory_doubles] = {};
    double* m = memory.size() >= memory_doubles ? memory.data() : local;
    const double h = interval_;
    const double k = std::floor(t / h);
    if (!(m[m_valid] == 1.0 && m[m_k] == k)) {
        load_points(k, m);
    }
    const double s = (t - k * h) / h;
    const SmallRotation rn = interpolate(m + m_logs_n, s, h);
    const SmallRotation rw = interpolate(m + m_logs_w, s, h);
    const double* base = m + m_points + m_point_size; // the point k
    const Mat3 n = rotation_matrix(rn.u) * Mat3::load(base);
    const Mat3 w = rotation_matrix(rw.u) * Mat3::load(base + 9);

    double angle = 0.0, angle_rate = 0.0, angle_acceleration = 0.0;
    if (iau_ != nullptr) {
        iau_angle(t, angle, angle_rate, angle_acceleration);
    } else {
        double du = 0.0, du_rate = 0.0, du_acceleration = 0.0;
        ut1_.at(t, du, du_rate, du_acceleration);
        angle = angle0_ + rate_ * (t + (du - ut1_0_));
        angle_rate = rate_ * (1.0 + du_rate);
        angle_acceleration = rate_ * du_acceleration;
    }
    const double c = std::cos(angle), sn = std::sin(angle);
    const Mat3 e = rot_p * c + rot_q * sn + rot_z;
    out.rotation_angle = angle;
    out.c_inertial_fixed = times_spin(n, c, sn) * w;
    // Angular velocities add along the chain GCRS -> CIRS -> TIRS -> ITRS.
    const Vec3 spin{0.0, 0.0, angle_rate};
    const Vec3 polar = e * rw.rate;        // CIRS components
    const Vec3 inner = n * (spin + polar); // GCRS components
    out.omega = rn.rate + inner;
    out.omega_rate =
        rn.acceleration + cross(rn.rate, inner) +
        n * (Vec3{0.0, 0.0, angle_acceleration} + cross(spin, polar) + e * rw.acceleration);
    return out;
}

} // namespace flukt
