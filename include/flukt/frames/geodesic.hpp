#pragma once

// Geodesics on an ellipsoid of revolution: the shortest paths along its surface. They come from
// Charles Karney's algorithms in GeographicLib (third_party/geographiclib), which are accurate
// to rounding for any two points, nearly opposite ones included.

#include <flukt/frames/earth.hpp>

#include <memory>

namespace flukt {

/// Geodesics on an ellipsoid (a sphere when its flattening is zero). Latitudes are geodetic,
/// angles in radians, azimuths clockwise from north, and distances in the unit of the
/// ellipsoid's equatorial radius.
class Geodesic {
public:
    explicit Geodesic(const Ellipsoid& ellipsoid);

    struct Inverse {
        double distance; ///< length of the geodesic
        double azimuth1; ///< its azimuth at the first point
        double azimuth2; ///< its azimuth at the second point, onwards
    };
    /// The geodesic from (lat1, lon1) to (lat2, lon2).
    Inverse inverse(double lat1, double lon1, double lat2, double lon2) const;

    struct Direct {
        double latitude;
        double longitude; ///< between -pi and pi
        double azimuth;   ///< the geodesic's azimuth there, onwards
    };
    /// The point `distance` along the geodesic that leaves (lat1, lon1) at `azimuth1`.
    Direct direct(double lat1, double lon1, double azimuth1, double distance) const;

    struct AlongAcross {
        double along;  ///< distance along the line to the foot of the perpendicular
        double across; ///< length of the perpendicular, positive to the right of the line
    };
    /// A point relative to the line that leaves (lat0, lon0) at `azimuth0`, a geodesic: the
    /// shortest geodesic from the line to the point meets it at a right angle, at its foot.
    /// `along` is negative behind (lat0, lon0) and lies within about half the circumference
    /// of it: of the two feet that a point far from the start has, the nearer one is taken.
    AlongAcross along_across(double lat0, double lon0, double azimuth0, double lat,
                             double lon) const;

private:
    struct Impl;
    std::shared_ptr<const Impl> impl_;
};

} // namespace flukt
