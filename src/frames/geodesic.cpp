#include <flukt/frames/geodesic.hpp>

#include <cmath>
#include <geodesic.h>
#include <numbers>

namespace flukt {

namespace {

constexpr double degrees = 180.0 / std::numbers::pi;
constexpr double radians = std::numbers::pi / 180.0;

/// GeographicLib sets its constants, global variables, in its first geod_init. Making that
/// call once, before any other, keeps threads that set up simulations at the same time from
/// setting them together.
void initialise_once() {
    static const bool done = [] {
        geod_geodesic g;
        geod_init(&g, 1.0, 0.0);
        return true;
    }();
    (void)done;
}

} // namespace

struct Geodesic::Impl {
    geod_geodesic g;
    double radius; ///< a mean radius, for the spherical steps in along_across
};

Geodesic::Geodesic(const Ellipsoid& ellipsoid) {
    initialise_once();
    auto impl = std::make_shared<Impl>();
    geod_init(&impl->g, ellipsoid.a, ellipsoid.f);
    impl->radius = ellipsoid.a * (1.0 - ellipsoid.f / 3.0);
    impl_ = std::move(impl);
}

Geodesic::Inverse Geodesic::inverse(double lat1, double lon1, double lat2, double lon2) const {
    double s12 = 0.0, azi1 = 0.0, azi2 = 0.0;
    geod_inverse(&impl_->g, lat1 * degrees, lon1 * degrees, lat2 * degrees, lon2 * degrees, &s12,
                 &azi1, &azi2);
    return {s12, azi1 * radians, azi2 * radians};
}

Geodesic::Direct Geodesic::direct(double lat1, double lon1, double azimuth1,
                                  double distance) const {
    double lat2 = 0.0, lon2 = 0.0, azi2 = 0.0;
    geod_direct(&impl_->g, lat1 * degrees, lon1 * degrees, azimuth1 * degrees, distance, &lat2,
                &lon2, &azi2);
    return {lat2 * radians, lon2 * radians, azi2 * radians};
}

Geodesic::AlongAcross Geodesic::along_across(double lat0, double lon0, double azimuth0, double lat,
                                             double lon) const {
    // The foot of the perpendicular, by steps along the line. Each step takes the geodesic from
    // the foot found so far to the point: its length, its angle with the line, its reduced
    // length m12 and its geodesic scale M12, and moves the foot by
    //     r atan2(m12 cos(angle), r M12).
    // On a sphere of radius r this is the right-angled spherical triangle's leg along the line,
    // exact; atan2 takes the nearer of a far point's two feet. On the ellipsoid, m12 and M12
    // make the step right to first order, so each step squares the error, and two or three
    // steps reach the rounding of the distances.
    const double r = impl_->radius;
    double along = 0.0;
    double across = 0.0;
    double foot_lat = lat0, foot_lon = lon0, foot_azimuth = azimuth0;
    geod_geodesicline line;
    geod_lineinit(&line, &impl_->g, lat0 * degrees, lon0 * degrees, azimuth0 * degrees,
                  GEOD_LATITUDE | GEOD_LONGITUDE | GEOD_AZIMUTH | GEOD_DISTANCE_IN);
    for (int i = 0; i < 50; ++i) {
        double distance = 0.0, azi1 = 0.0, m12 = 0.0, big_m12 = 0.0;
        geod_geninverse(&impl_->g, foot_lat * degrees, foot_lon * degrees, lat * degrees,
                        lon * degrees, &distance, &azi1, nullptr, &m12, &big_m12, nullptr, nullptr);
        if (distance == 0.0) {
            // The point lies on the line.
            return {along, 0.0};
        }
        const double angle = azi1 * radians - foot_azimuth;
        across = std::copysign(distance, std::sin(angle));
        const double correction = r * std::atan2(m12 * std::cos(angle), r * big_m12);
        along += correction;
        // 10 nm, well above the rounding of distances of thousands of kilometres.
        if (std::abs(correction) <= 1e-8 * (1.0 + std::abs(along) / r)) {
            break;
        }
        geod_position(&line, along, &foot_lat, &foot_lon, &foot_azimuth);
        foot_lat *= radians;
        foot_lon *= radians;
        foot_azimuth *= radians;
    }
    return {along, across};
}

} // namespace flukt
