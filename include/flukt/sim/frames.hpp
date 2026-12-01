#pragma once

#include <flukt/frames/bodies.hpp>
#include <flukt/frames/ephemeris.hpp>
#include <flukt/frames/earth.hpp>
#include <flukt/frames/orientation.hpp>
#include <flukt/time/time.hpp>

#include <memory>
#include <optional>
#include <span>
#include <string>

namespace flukt {

class Terrain;

enum class CentralBodyKind {
    flat,     ///< An infinite, non-rotating plane with constant gravity.
    ellipsoid ///< A rotating body with a reference ellipsoid.
};

/// The central body, described by data.
struct CentralBody {
    std::string name = "earth";
    CentralBodyKind kind = CentralBodyKind::ellipsoid;
    Ellipsoid ellipsoid = wgs84;
    double mu = earth_mu;
    double j2 = earth_j2; ///< NaN where no value is known; the J2 model then needs one.
    double rotation_rate = earth_rotation_rate;
    double surface_gravity = standard_gravity; ///< For constant gravity.
    /// The body's data (gravitational parameters, IAU rotation), or null for the flat Earth.
    const BodyData* data = nullptr;

    bool earth() const noexcept { return name == "earth"; }
};

/// The frame in which the equations of motion are integrated.
enum class IntegrationFrame {
    flat,     ///< The north-east-down frame of a flat Earth.
    inertial, ///< Centred on the body, not rotating (ICRF axes with frozen or full orientation:
              ///< for the Earth, the GCRS).
    fixed     ///< Centred on the body, rotating with it.
};

/// The central body, the frames and the epoch of a simulation. Fixed for the whole run.
struct FrameSetup {
    CentralBody body;
    IntegrationFrame frame = IntegrationFrame::inertial;
    std::optional<Epoch> epoch;
    /// How the body-fixed frame turns relative to the inertial frame; null for a flat Earth.
    std::shared_ptr<const BodyOrientation> orientation;
    /// Where the positions of the Sun, the Moon and the planets come from (run.ephemerides):
    /// ERFA's analytic ephemerides by default, or a JPL file; null without either.
    std::shared_ptr<const Ephemeris> ephemeris;
    /// The height of the ground (run.terrain); null for the reference surface itself.
    std::shared_ptr<const Terrain> terrain;

    bool flat() const noexcept { return body.kind == CentralBodyKind::flat; }
    /// The orientation mode; simple for a flat Earth.
    OrientationMode orientation_mode() const noexcept {
        return orientation ? orientation->mode() : OrientationMode::simple;
    }
    /// True if the body's angular velocity is the same at all times.
    bool constant_rotation() const noexcept { return !orientation || orientation->constant_rate(); }
};

/// How the body-fixed frame moves, in the components of the integration frame.
struct IntegrationFrameMotion {
    Mat3 c_int_fixed = Mat3::identity(); ///< Maps fixed components to the integration frame.
    /// Angular velocity of the body-fixed frame relative to inertial space, and its time
    /// derivative, in integration-frame components. Zero for a flat Earth.
    Vec3 omega;
    Vec3 omega_rate;
    FrameMotion inertial; ///< The same motion relative to the inertial frame.
};

/// The motion of the body-fixed frame at time t. `memory` is as for BodyOrientation::at.
IntegrationFrameMotion integration_frame_motion(const FrameSetup& f, double t,
                                                std::span<double> memory) noexcept;

} // namespace flukt
