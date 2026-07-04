#include <drone_mapper/MockMovement.h>

#include <mp-units/systems/si/math.h>

#include <algorithm>
#include <cmath>
#include <string>

namespace drone_mapper {

// ============================================================
// Implemented code
// ============================================================

MockMovement::MockMovement(MockGPS& gps, const IMap3D& hidden_map, types::DroneConfigData drone_config)
    : gps_(gps), hidden_map_(hidden_map), drone_config_(drone_config) {}

std::array<long, 3> MockMovement::cellIndex(const Position3D& pos) const {
    const auto config = hidden_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    return {
        static_cast<long>(std::floor((pos.x.force_numerical_value_in(cm) - ox) / res_cm)),
        static_cast<long>(std::floor((pos.y.force_numerical_value_in(cm) - oy) / res_cm)),
        static_cast<long>(std::floor((pos.z.force_numerical_value_in(cm) - oz) / res_cm)),
    };
}

Position3D MockMovement::cellCenter(const std::array<long, 3>& index) const {
    const auto config = hidden_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    return Position3D{
        (ox + (static_cast<double>(index[0]) + 0.5) * res_cm) * x_extent[cm],
        (oy + (static_cast<double>(index[1]) + 0.5) * res_cm) * y_extent[cm],
        (oz + (static_cast<double>(index[2]) + 0.5) * res_cm) * z_extent[cm],
    };
}

namespace {

// A drone's own radius bounds how many samples-per-resolution-cm are
// actually needed to keep the sampling-driven padding (spacing/2 - see
// checkCollision's touching-coverage derivation) from dominating check_r.
struct SweepSampling {
    double check_r_cm;
    int samples_per_resolution;
};

// Picks a sample spacing (as a divisor N of the map's resolution) so the
// resulting padding, spacing/2, never exceeds the drone's own radius -
// i.e. check_r never grows past roughly 2x the drone's true size, instead
// of always paying a flat resolution/2 regardless of how small the drone
// is relative to the map's resolution. A drone whose radius already
// exceeds resolution/2 gets N=1 (today's original, unsampled-up behavior)
// since no extra sampling would meaningfully tighten anything for it.
// kMaxSamplesPerResolution bounds worst-case sampling cost for a near-zero
// radius, where the formula would otherwise call for arbitrarily dense
// sampling.
SweepSampling computeSweepSampling(double radius_cm, double resolution_cm) {
    constexpr int kMaxSamplesPerResolution = 20;
    int samples_per_resolution = kMaxSamplesPerResolution;
    if (radius_cm > 1e-9) {
        samples_per_resolution = std::clamp(
            static_cast<int>(std::ceil(resolution_cm / (2.0 * radius_cm))), 1, kMaxSamplesPerResolution);
    }
    const double spacing_cm = resolution_cm / static_cast<double>(samples_per_resolution);
    return SweepSampling{radius_cm + spacing_cm * 0.5, samples_per_resolution};
}

// The actual sphere-vs-AABB scan, factored out so it can be run twice with
// different centers/radii (see checkPointCollision below): once from the
// exact query point at the drone's true check_r for the precise answer, and
// once (conservatively) from a cell's center at an enlarged radius to test
// whether the *whole cell* can be cached as permanently safe.
std::string scanForBlocker(const IMap3D& map, const Position3D& center, double check_r) {
    const auto config = map.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    const double px = center.x.force_numerical_value_in(cm);
    const double py = center.y.force_numerical_value_in(cm);
    const double pz = center.z.force_numerical_value_in(cm);

    const auto steps = static_cast<long>(std::ceil(check_r / res_cm)) + 1;
    const auto cix = static_cast<long>(std::floor((px - ox) / res_cm));
    const auto ciy = static_cast<long>(std::floor((py - oy) / res_cm));
    const auto ciz = static_cast<long>(std::floor((pz - oz) / res_cm));
    const double check_r_sq = check_r * check_r;

    for (long dx = -steps; dx <= steps; ++dx) {
        for (long dy = -steps; dy <= steps; ++dy) {
            for (long dz = -steps; dz <= steps; ++dz) {
                const double x_min = ox + static_cast<double>(cix + dx) * res_cm;
                const double y_min = oy + static_cast<double>(ciy + dy) * res_cm;
                const double z_min = oz + static_cast<double>(ciz + dz) * res_cm;
                const double x_max = x_min + res_cm;
                const double y_max = y_min + res_cm;
                const double z_max = z_min + res_cm;

                const Position3D cell_center{
                    ((x_min + x_max) * 0.5) * x_extent[cm],
                    ((y_min + y_max) * 0.5) * y_extent[cm],
                    ((z_min + z_max) * 0.5) * z_extent[cm],
                };
                // atVoxel already returns OutOfBounds for a cell outside the
                // map, so this naturally treats "the sphere reaches past the
                // map edge" as blocking too, same as before.
                const auto voxel = map.atVoxel(cell_center);
                if (voxel != types::VoxelOccupancy::Occupied
                    && voxel != types::VoxelOccupancy::OutOfBounds) {
                    continue;
                }

                const double clamped_x = std::min(std::max(px, x_min), x_max);
                const double clamped_y = std::min(std::max(py, y_min), y_max);
                const double clamped_z = std::min(std::max(pz, z_min), z_max);
                const double dist_sq = (px - clamped_x) * (px - clamped_x)
                    + (py - clamped_y) * (py - clamped_y) + (pz - clamped_z) * (pz - clamped_z);
                if (dist_sq < check_r_sq) {
                    const char* what =
                        (voxel == types::VoxelOccupancy::OutOfBounds) ? "out of bounds near (" : "hit occupied voxel at (";
                    return std::string(what)
                        + std::to_string(cell_center.x.force_numerical_value_in(cm)) + ", "
                        + std::to_string(cell_center.y.force_numerical_value_in(cm)) + ", "
                        + std::to_string(cell_center.z.force_numerical_value_in(cm)) + ")";
                }
            }
        }
    }
    return {};
}

} // namespace

// True continuous sphere-vs-AABB geometric test: the drone's collision
// sphere (radius, plus a sampling-driven margin - see computeSweepSampling
// and checkCollision's own comment for the touching-coverage derivation) is
// checked against the true bounding box of every nearby voxel, not against
// a discrete grid of sample points - this catches any real overlap,
// including cases a resolution-spaced sample grid would step over entirely
// (e.g. a drone whose radius is smaller than half the resolution, where a
// point-sample grid degenerates to testing only the exact center point).
//
// Layered on top: a Minkowski-sum-style cache (known_safe_cells_).
// hidden_map_ is static ground truth for the whole mission - nothing in it
// ever changes - so a cell proven safe can be cached forever with zero
// invalidation concern. The subtlety: queries here are arbitrary continuous
// points along a flight path, not just grid-cell centers, so naively
// caching "is pos's containing cell safe" by testing only that cell's
// *center* would be unsound - a point near the cell's edge could be closer
// to an obstacle than the center is, giving a false "safe". Fixed by
// testing the *whole cell* conservatively: scan from the cell's center
// using an enlarged radius (check_r plus the cell's own half-diagonal,
// resolution*sqrt(3)/2) - if nothing is found even with that inflated
// margin, then *every* point anywhere in the cell is guaranteed at least
// check_r from any blocker, so the cell is safe to cache unconditionally.
// If the enlarged scan does find something, that's inconclusive for the
// exact query point (the blocker might still be farther than check_r away
// from it specifically), so this falls back to the plain exact-radius scan
// from the real query point, uncached.
std::string MockMovement::checkPointCollision(const Position3D& pos) const {
    const auto index = cellIndex(pos);
    if (known_safe_cells_.contains(index)) {
        return {};
    }

    const double res_cm = hidden_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const auto sampling = computeSweepSampling(drone_config_.radius.force_numerical_value_in(cm), res_cm);
    const double half_diagonal_cm = res_cm * std::sqrt(3.0) / 2.0;

    if (scanForBlocker(hidden_map_, cellCenter(index), sampling.check_r_cm + half_diagonal_cm).empty()) {
        known_safe_cells_.insert(index);
        return {};
    }
    return scanForBlocker(hidden_map_, pos, sampling.check_r_cm);
}

// Sweeps the point-collision check along the straight-line path from `start`
// to `end`, sampled every computeSweepSampling-derived spacing, so obstacles
// between the old and new position are caught, not just an obstacle exactly
// at the destination. That spacing (not a flat resolution) is what makes
// the padding baked into checkPointCollision's check_r exactly enough:
// two samples one spacing apart have touching coverage (see
// computeSweepSampling's comment), leaving no gap a thin wall could hide in,
// while not over-paying a full resolution/2 for drones much smaller than
// the map's resolution.
std::string MockMovement::checkCollision(const Position3D& start, const Position3D& end) const {
    const double dx_cm = (end.x - start.x).force_numerical_value_in(cm);
    const double dy_cm = (end.y - start.y).force_numerical_value_in(cm);
    const double dz_cm = (end.z - start.z).force_numerical_value_in(cm);
    const double total_cm = std::sqrt(dx_cm * dx_cm + dy_cm * dy_cm + dz_cm * dz_cm);

    if (total_cm == 0.0) {
        return checkPointCollision(end);
    }

    const double res_cm = hidden_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const auto sampling = computeSweepSampling(drone_config_.radius.force_numerical_value_in(cm), res_cm);
    const int samples =
        static_cast<int>(std::ceil(total_cm / res_cm * static_cast<double>(sampling.samples_per_resolution)));

    for (int i = 1; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Position3D sample{
            start.x + t * dx_cm * x_extent[cm],
            start.y + t * dy_cm * y_extent[cm],
            start.z + t * dz_cm * z_extent[cm],
        };
        const auto collision = checkPointCollision(sample);
        if (!collision.empty()) {
            return collision;
        }
    }
    return {};
}

namespace {

// Defense-in-depth bounds check duplicated from DroneControlImpl::validateMovement
// (see MappingAlgorithmImpl.h "MockMovement vs MappingAlgorithmImpl" design note /
// CLAUDE.md) rather than shared with it: MockMovement stands in for a real hardware
// movement driver, which in production would not be able to rely on an upstream
// caller having already validated the command. Deliberately kept independent so
// this check still fires even if the caller-side validation is ever removed or
// bypassed. Uses the exact same strict `>` comparison (a value exactly at the max
// is legal) as DroneControlImpl::validateMovement, so this is a pure no-op for any
// command DroneControlImpl already lets through.
std::string checkRotateLimit(HorizontalAngle angle, const types::DroneConfigData& drone) {
    if (angle.force_numerical_value_in(deg) > drone.max_rotate.force_numerical_value_in(deg)) {
        return "rotation angle " + std::to_string(angle.force_numerical_value_in(deg))
            + " exceeds max " + std::to_string(drone.max_rotate.force_numerical_value_in(deg));
    }
    return {};
}

std::string checkAdvanceLimit(PhysicalLength distance, const types::DroneConfigData& drone) {
    if (std::abs(distance.force_numerical_value_in(cm)) > drone.max_advance.force_numerical_value_in(cm)) {
        return "advance distance " + std::to_string(distance.force_numerical_value_in(cm))
            + " exceeds max " + std::to_string(drone.max_advance.force_numerical_value_in(cm));
    }
    return {};
}

std::string checkElevateLimit(PhysicalLength distance, const types::DroneConfigData& drone) {
    if (std::abs(distance.force_numerical_value_in(cm)) > drone.max_elevate.force_numerical_value_in(cm)) {
        return "elevate distance " + std::to_string(distance.force_numerical_value_in(cm))
            + " exceeds max " + std::to_string(drone.max_elevate.force_numerical_value_in(cm));
    }
    return {};
}

} // namespace

// Skeleton implementation — adjusts GPS heading by signed angle.
types::MovementResult MockMovement::rotate(types::RotationDirection direction, HorizontalAngle angle) {
    const auto limit_error = checkRotateLimit(angle, drone_config_);
    if (!limit_error.empty()) {
        return types::MovementResult{false, limit_error};
    }

    const Orientation current = gps_.heading();
    const HorizontalAngle signed_angle =
        (direction == types::RotationDirection::Left) ? angle : -angle;
    gps_.setHeading(Orientation{current.horizontal + signed_angle, current.altitude});
    return types::MovementResult{true, {}};
}

// Computes new x,y from heading + distance, checks collision along the swept
// path, updates GPS.
types::MovementResult MockMovement::advance(PhysicalLength distance) {
    const auto limit_error = checkAdvanceLimit(distance, drone_config_);
    if (!limit_error.empty()) {
        return types::MovementResult{false, limit_error};
    }

    const Position3D pos = gps_.position();
    const Orientation heading = gps_.heading();

    const double dist_cm = distance.force_numerical_value_in(cm);
    const double cos_h = si::cos(heading.horizontal).force_numerical_value_in(mp::one);
    const double sin_h = si::sin(heading.horizontal).force_numerical_value_in(mp::one);

    const Position3D new_pos{
        pos.x + dist_cm * cos_h * x_extent[cm],
        pos.y + dist_cm * sin_h * y_extent[cm],
        pos.z,
    };

    const auto collision = checkCollision(pos, new_pos);
    if (!collision.empty()) {
        return types::MovementResult{false, "advance failed: " + collision};
    }

    gps_.setPosition(new_pos);
    return types::MovementResult{true, {}};
}

// Updates z position by distance, checks collision along the swept path.
types::MovementResult MockMovement::elevate(PhysicalLength distance) {
    const auto limit_error = checkElevateLimit(distance, drone_config_);
    if (!limit_error.empty()) {
        return types::MovementResult{false, limit_error};
    }

    const Position3D pos = gps_.position();

    const Position3D new_pos{
        pos.x,
        pos.y,
        pos.z + distance.force_numerical_value_in(cm) * z_extent[cm],
    };

    const auto collision = checkCollision(pos, new_pos);
    if (!collision.empty()) {
        return types::MovementResult{false, "elevate failed: " + collision};
    }

    gps_.setPosition(new_pos);
    return types::MovementResult{true, {}};
}

} // namespace drone_mapper
