#pragma once

// The orientation of a central body: how its body-fixed frame turns relative to the inertial
// frame. For the Earth the model is IAU 2006/2000A through ERFA, and the body-fixed frame is the
// ITRS; for other bodies it is the IAU rotation model of the body (bodies.hpp). Three modes trade
// accuracy for cost:
//
//   simple  a spin about the z axis at a constant rate. The inertial frame has its z axis along
//           the Earth's rotation axis; no precession, nutation or polar motion.
//   frozen  the full orientation (for the Earth: precession, nutation, polar motion) computed
//           once at the epoch; after that only the rotation angle advances, linearly in time.
//           The inertial frame has the axes of the ICRF (for the Earth: the GCRS).
//   full    the full orientation all along: the slowly moving parts are computed exactly at
//           points `interval` seconds apart and interpolated smoothly in between; the rotation
//           angle is exact. The inertial frame has the axes of the ICRF.
//
// The fixed frame is c_inertial_fixed = N * R3(era)^T * W, where N maps the celestial
// intermediate frame (CIRS) to the GCRS (precession and nutation), era is the Earth rotation
// angle and W maps the ITRS to the terrestrial intermediate frame (TIRS, polar motion). In the
// simple mode N and W are identities. For other bodies N gives the direction of the pole (right
// ascension and declination), W is the identity, and the angle is the prime meridian angle.

#include <flukt/frames/bodies.hpp>
#include <flukt/frames/jpl.hpp>
#include <flukt/math/mat3.hpp>
#include <flukt/math/vec3.hpp>
#include <flukt/time/time.hpp>

#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace flukt {

enum class OrientationMode { simple, frozen, full };

std::string_view to_string(OrientationMode mode) noexcept;

/// Measured Earth orientation, as published by the IERS: one row of constants, or a table along
/// UTC dates. Missing quantities are zero.
struct EarthOrientationData {
    std::vector<double> mjd;           ///< UTC dates of the rows (MJD); empty for constants.
    std::vector<double> ut1_minus_utc; ///< UT1 - UTC, s.
    /// Excess length of day, s: how much longer than 86400 s the Earth takes to turn, which
    /// sets how fast UT1 - UTC changes. Optional; in a table it refines the interpolation.
    std::vector<double> lod;
    std::vector<double> x, y;   ///< Polar motion, rad.
    std::vector<double> dx, dy; ///< Celestial pole offsets from IAU 2006/2000A, rad.
};

/// Earth orientation data read from a file of the IERS.
struct EarthOrientationFile {
    /// One row per day. A value a row lacks (such as the length of day of predictions) is NaN;
    /// each quantity is interpolated over the rows that have it.
    EarthOrientationData data;
    std::string format;      ///< "finals2000A" or "EOP 20 C04"
    double predictions_from; ///< MJD of the first predicted row; NaN if there is none
};

/// Reads Earth orientation data in one of the formats of the IERS:
/// - finals2000A (finals2000A.all, finals2000A.data, finals.all.iau2000.txt), with Bulletin B's
///   final values where it has them and Bulletin A's rapid values and predictions after;
/// - EOP 20 C04 (EOP_20_C04_one_file_1962-now.txt), final values.
/// Throws flukt::Error if the text is neither.
EarthOrientationFile read_earth_orientation(std::string_view text);

/// How the Earth-fixed frame moves relative to the inertial frame at one moment.
struct FrameMotion {
    Mat3 c_inertial_fixed = Mat3::identity(); ///< Maps fixed components to inertial ones.
    /// Angular velocity of the fixed frame relative to the inertial frame, inertial components.
    Vec3 omega;
    /// The time derivative of `omega`, inertial components.
    Vec3 omega_rate;
    /// The rotation angle in rad, not reduced to [0, 2 pi): the Earth rotation angle, or the
    /// prime meridian angle W of other bodies.
    double rotation_angle = 0.0;
};

/// A central body's orientation over a run. Immutable; shared by every run of a model.
class BodyOrientation {
public:
    struct Settings {
        OrientationMode mode = OrientationMode::simple;
        /// Full mode: seconds between the moments where the orientation is computed exactly.
        double interval = 3600.0;
        EarthOrientationData data;
        /// Other bodies: the orientation from a JPL binary PCK file instead of the IAU model,
        /// such as JPL's orientation of the Moon. `file_frame` is the file's frame for the body,
        /// and `file_from_fixed` maps the components of the body-fixed frame to those of the
        /// file's frame (for the Moon's mean-Earth frame, a constant rotation from its principal
        /// axes; the identity for the principal axes themselves).
        std::shared_ptr<const JplOrientation> file;
        int file_frame = 0;
        Mat3 file_from_fixed = Mat3::identity();
    };

    /// `iau` is the body's IAU rotation model, or null for the Earth (ERFA). `rotation_rate` is
    /// the rate of the simple mode without an epoch. Throws flukt::Error if the mode needs an
    /// epoch or ERFA that is missing, or if the data are inconsistent or do not cover the epoch.
    BodyOrientation(const Settings& settings, const std::optional<Epoch>& epoch,
                    double rotation_rate, const BodyData* iau = nullptr);

    OrientationMode mode() const noexcept { return mode_; }
    /// True when the angular velocity never changes (simple and frozen).
    bool constant_rate() const noexcept { return mode_ != OrientationMode::full; }
    /// Per-run memory for at(), in doubles; zero except in the full mode.
    int memory_size() const noexcept { return mode_ == OrientationMode::full ? memory_doubles : 0; }

    /// The motion at simulation time t (seconds since the epoch). In the full mode `memory`
    /// (memory_size() doubles, all zero at first) keeps the last exactly computed points between
    /// calls; null works too, but is slower. Results never depend on what the memory held.
    FrameMotion at(double t, std::span<double> memory) const noexcept;

    /// The rotation angle at simulation time t, in rad, not reduced to [0, 2 pi).
    double rotation_angle(double t) const noexcept;

    /// Maps inertial-frame components to the ICRF axes: the identity in the frozen and full
    /// modes; in the simple mode, whose inertial frame follows the body's axis, the body's pole
    /// orientation at the epoch (the identity without an epoch).
    const Mat3& icrf_from_inertial() const noexcept { return icrf_from_inertial_; }

    /// The motion at time zero, computed once.
    const FrameMotion& at_start() const noexcept { return start_; }

    /// UT1 - TAI in seconds at simulation time t, as the Earth rotation angle uses it; 0
    /// without an epoch.
    double ut1_minus_tai(double t) const noexcept;

    /// Earth orientation data at simulation time t: polar motion and pole offsets in rad, and
    /// UT1 - TAI in s, with its first and second time derivatives.
    struct Values {
        double ut1_minus_tai = 0.0, ut1_rate = 0.0, ut1_acceleration = 0.0;
        double x = 0.0, y = 0.0, dx = 0.0, dy = 0.0;
    };
    Values data_at(double t) const noexcept;
    /// True if Earth orientation data with polar motion were given.
    bool has_polar_motion() const noexcept { return polar_motion_; }

    /// W at time t as the body-fixed frame has it: maps the components of the body-fixed frame
    /// (the ITRS) to those of the terrestrial intermediate frame (polar motion and the TIO
    /// locator). The identity in the simple mode, for other bodies and without ERFA; at the
    /// epoch in the frozen mode.
    Mat3 polar_motion(double t) const noexcept;
    /// The rate of UT1 - TAI at time t (s/s), as the rotation angle uses it.
    double ut1_rate(double t) const noexcept;

    /// The exactly computed parts at time t: N (CIRS to GCRS) and W (ITRS to TIRS); for other
    /// bodies, N from the pole direction and W the identity.
    void exact_parts(double t, Mat3& n, Mat3& w) const noexcept;

    static constexpr int memory_doubles = 92;

private:
    /// A quantity of the data, along TAI seconds since the epoch: piecewise cubic with a
    /// continuous first derivative between the rows of a table, and continued with the value
    /// and rate of the nearest end beyond them. A constant may have a rate.
    struct Series {
        std::vector<double> t; ///< Empty for a constant.
        std::vector<double> v;
        std::vector<double> slope;
        void prepare(const std::vector<double>* given_slopes);
        void at(double time, double& value, double& rate, double& acceleration) const noexcept;
        double at(double time) const noexcept;
    };

    void load_points(double k, double* memory) const noexcept;
    /// The IAU prime meridian angle at simulation time t (rad), with its rate and acceleration.
    void iau_angle(double t, double& angle, double& rate, double& acceleration) const noexcept;
    /// Days of TDB since J2000.0 at simulation time t (TT plus TDB - TT at the epoch; TDB - TT
    /// changes by less than 0.04 ms a day).
    double days_since_j2000(double t) const noexcept;

    OrientationMode mode_;
    const BodyData* iau_ = nullptr; ///< Null for the Earth.
    double interval_;
    double rate_;   ///< Earth rotation angle per second of UT1.
    double angle0_; ///< Earth rotation angle at the epoch.
    bool has_epoch_ = false;
    JulianDate tt0_;
    double tdb_minus_tt_ = 0.0; ///< At the epoch, s.
    std::shared_ptr<const JplOrientation> file_;
    int file_frame_ = 0;
    Mat3 file_from_fixed_ = Mat3::identity();
    /// The file's Euler angles at simulation time t, with their rates and accelerations; not a
    /// number if the file does not cover the time.
    void file_angles(double t, double angle[3], double rate[3], double acceleration[3]) const noexcept;
    Series ut1_, x_, y_, dx_, dy_;
    double ut1_0_ = 0.0;     ///< UT1 - TAI at the epoch.
    bool polar_motion_ = false;
    double ut1_rate0_ = 0.0; ///< Its rate at the epoch.
    double spin_rate_ = 0.0; ///< Simple and frozen: the rate of the Earth rotation angle.
    // Simple and frozen: c_inertial_fixed = a cos(angle) + b sin(angle) + d.
    Mat3 a_, b_, d_;
    Vec3 axis_; ///< The rotation axis (the CIP) in the inertial frame.
    Mat3 icrf_from_inertial_ = Mat3::identity();
    FrameMotion start_;
};

} // namespace flukt
