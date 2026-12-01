#pragma once

// The height of the ground: a general model of the central body's surface that any part of a
// simulation can ask, at any point (run.terrain).

#include <flukt/math/mat3.hpp>
#include <flukt/math/table.hpp>
#include <flukt/math/vec3.hpp>

#include <memory>
#include <span>

namespace flukt {

struct FrameSetup;

/// The terrain: its height above the reference surface (the ellipsoid, or the flat Earth's
/// plane) over the surface's two coordinates: geodetic latitude and longitude (rad) on a round
/// body, north and east of the origin (m) on a flat Earth. A constant, or a table interpolated
/// between its points. Immutable and shared.
class Terrain {
public:
    /// The same height everywhere.
    explicit Terrain(double height = 0.0) : height_(height) {}
    /// A table of two inputs. `swapped`: its first axis is the second coordinate (longitude or
    /// east) rather than the first. `longitude`: the second coordinate is a longitude, which may
    /// be taken a turn further round.
    Terrain(std::shared_ptr<const Table> table, bool swapped, bool longitude);

    /// Integers of cache a lookup needs (the table's interval cache), or zero.
    int cache_size() const noexcept { return table_ ? table_->dimensions() : 0; }
    bool constant() const noexcept { return !table_; }
    const Table* table() const noexcept { return table_.get(); }

    struct Height {
        double height = 0.0;
        double d_first = 0.0;  ///< Partial derivative along the first coordinate.
        double d_second = 0.0; ///< Along the second.
        bool outside = false;  ///< Outside an error-mode range of the table.
    };
    /// The height at (latitude, longitude) or (north, east). A longitude outside the table's
    /// axis is taken a turn further round where that brings it inside.
    Height at(double first, double second, std::span<int> cache) const noexcept;

private:
    double height_ = 0.0;
    std::shared_ptr<const Table> table_;
    bool swapped_ = false;
    bool longitude_ = false;
};

/// The terrain under a point, and the point relative to it.
struct TerrainPoint {
    double height_above = 0.0;   ///< The point's height above the terrain, along the vertical.
    double terrain_height = 0.0; ///< The terrain's height above the reference surface.
    /// The terrain's upward unit normal and the local vertical, body-fixed frame.
    Vec3 normal{0.0, 0.0, -1.0};
    Vec3 up{0.0, 0.0, -1.0};
    double first = 0.0, second = 0.0; ///< The point's latitude and longitude, or north and east.
    bool outside = false;
};

/// The terrain under a point given in the body-fixed frame (on a flat Earth, north-east-down),
/// with the terrain's slope turned into its normal.
TerrainPoint terrain_under(const FrameSetup& frames, const Vec3& fixed,
                           std::span<int> cache) noexcept;

} // namespace flukt
