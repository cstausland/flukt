#include <flukt/frames/earth.hpp>
#include <flukt/models/terrain.hpp>
#include <flukt/sim/frames.hpp>

#include <array>
#include <cmath>
#include <numbers>

namespace flukt {

Terrain::Terrain(std::shared_ptr<const Table> table, bool swapped, bool longitude)
    : table_(std::move(table)), swapped_(swapped), longitude_(longitude) {}

Terrain::Height Terrain::at(double first, double second, std::span<int> cache) const noexcept {
    Height out;
    if (!table_) {
        out.height = height_;
        return out;
    }
    if (longitude_) {
        // The longitude a turn further round, where that brings it within the table.
        constexpr double turn = 2.0 * std::numbers::pi;
        const std::vector<double>& axis = table_->axis(swapped_ ? 0 : 1);
        if (second < axis.front() && second + turn <= axis.back()) {
            second += turn;
        } else if (second > axis.back() && second - turn >= axis.front()) {
            second -= turn;
        }
    }
    std::array<double, 2> x = swapped_ ? std::array<double, 2>{second, first}
                                       : std::array<double, 2>{first, second};
    std::array<double, 2> gradient{};
    const std::vector<double>& values = table_->values();
    out.height = table_->interpolate_gradient(
        x, cache, out.outside, [&values](std::size_t i) { return values[i]; }, gradient);
    out.d_first = swapped_ ? gradient[1] : gradient[0];
    out.d_second = swapped_ ? gradient[0] : gradient[1];
    return out;
}

TerrainPoint terrain_under(const FrameSetup& frames, const Vec3& fixed,
                           std::span<int> cache) noexcept {
    TerrainPoint out;
    const Terrain flat_ground;
    const Terrain& terrain = frames.terrain ? *frames.terrain : flat_ground;
    // The slopes north and east (rise per metre), and the axes of north-east-down.
    double slope_north = 0.0, slope_east = 0.0, height = 0.0;
    Mat3 c_fixed_ned_here = Mat3::identity();
    if (frames.flat()) {
        out.first = fixed.x;
        out.second = fixed.y;
        height = -fixed.z;
        const Terrain::Height t = terrain.at(out.first, out.second, cache);
        out.terrain_height = t.height;
        out.outside = t.outside;
        slope_north = t.d_first;
        slope_east = t.d_second;
    } else {
        const Ellipsoid& e = frames.body.ellipsoid;
        const Geodetic g = fixed_to_geodetic(fixed, e);
        out.first = g.latitude;
        out.second = g.longitude;
        height = g.altitude;
        const Terrain::Height t = terrain.at(g.latitude, g.longitude, cache);
        out.terrain_height = t.height;
        out.outside = t.outside;
        if (!terrain.constant()) {
            // Radii of curvature in the meridian and along the prime vertical.
            const double s = std::sin(g.latitude);
            const double w = std::sqrt(1.0 - e.e2() * s * s);
            const double meridian = e.a * (1.0 - e.e2()) / (w * w * w);
            const double prime = e.a / w;
            slope_north = t.d_first / (meridian + t.height);
            const double across = (prime + t.height) * std::cos(g.latitude);
            slope_east = across > 0.0 ? t.d_second / across : 0.0;
        }
        c_fixed_ned_here = c_fixed_ned(g.latitude, g.longitude);
    }
    out.height_above = height - out.terrain_height;
    const Vec3 normal_ned = normalized(Vec3{-slope_north, -slope_east, -1.0});
    out.normal = c_fixed_ned_here * normal_ned;
    out.up = c_fixed_ned_here * Vec3{0.0, 0.0, -1.0};
    return out;
}

} // namespace flukt
