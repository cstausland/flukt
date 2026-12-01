#include <flukt/sim/frames.hpp>

namespace flukt {

IntegrationFrameMotion integration_frame_motion(const FrameSetup& f, double t,
                                                std::span<double> memory) noexcept {
    IntegrationFrameMotion out;
    if (f.flat() || !f.orientation) {
        return out;
    }
    out.inertial = t == 0.0 ? f.orientation->at_start() : f.orientation->at(t, memory);
    const FrameMotion& m = out.inertial;
    if (f.frame == IntegrationFrame::inertial) {
        out.c_int_fixed = m.c_inertial_fixed;
        out.omega = m.omega;
        out.omega_rate = m.omega_rate;
    } else {
        // In the fixed frame's own components. The derivative of these components equals the
        // inertial derivative rotated, because omega x omega = 0.
        out.omega = transpose_times(m.c_inertial_fixed, m.omega);
        out.omega_rate = transpose_times(m.c_inertial_fixed, m.omega_rate);
    }
    return out;
}

} // namespace flukt
