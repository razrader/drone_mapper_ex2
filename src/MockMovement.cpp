#include <drone_mapper/MockMovement.h>

#include <mp-units/systems/si/math.h>

#include <cmath>
#include <string>

namespace drone_mapper {

// ============================================================
// Implemented code
// ============================================================

MockMovement::MockMovement(MockGPS& gps, const IMap3D& hidden_map, types::DroneConfigData drone_config)
    : gps_(gps), hidden_map_(hidden_map), drone_config_(drone_config) {}

namespace {

// Returns empty string if no collision, or a description of what was hit.
std::string checkCollision(const IMap3D& map, const Position3D& pos, PhysicalLength radius) {
    const auto res = map.getMapConfig().resolution;
    const double r_cm = radius.force_numerical_value_in(cm);
    const double res_cm = res.force_numerical_value_in(cm);
    // Expand by half a voxel so we catch voxels that partially intersect the sphere.
    const double check_r = r_cm + res_cm * 0.5;
    const int steps = static_cast<int>(std::ceil(check_r / res_cm));

    for (int dx = -steps; dx <= steps; ++dx) {
        for (int dy = -steps; dy <= steps; ++dy) {
            for (int dz = -steps; dz <= steps; ++dz) {
                const double ox = dx * res_cm;
                const double oy = dy * res_cm;
                const double oz = dz * res_cm;
                if (ox * ox + oy * oy + oz * oz > check_r * check_r) {
                    continue;
                }
                const Position3D sample{
                    pos.x + ox * x_extent[cm],
                    pos.y + oy * y_extent[cm],
                    pos.z + oz * z_extent[cm],
                };
                const auto voxel = map.atVoxel(sample);
                if (voxel == types::VoxelOccupancy::Occupied) {
                    return "hit occupied voxel at ("
                        + std::to_string(sample.x.force_numerical_value_in(cm)) + ", "
                        + std::to_string(sample.y.force_numerical_value_in(cm)) + ", "
                        + std::to_string(sample.z.force_numerical_value_in(cm)) + ")";
                }
                if (voxel == types::VoxelOccupancy::OutOfBounds) {
                    return "out of bounds at ("
                        + std::to_string(sample.x.force_numerical_value_in(cm)) + ", "
                        + std::to_string(sample.y.force_numerical_value_in(cm)) + ", "
                        + std::to_string(sample.z.force_numerical_value_in(cm)) + ")";
                }
            }
        }
    }
    return {};
}

} // namespace

// Skeleton implementation — adjusts GPS heading by signed angle.
types::MovementResult MockMovement::rotate(types::RotationDirection direction, HorizontalAngle angle) {
    const Orientation current = gps_.heading();
    const HorizontalAngle signed_angle =
        (direction == types::RotationDirection::Left) ? angle : -angle;
    gps_.setHeading(Orientation{current.horizontal + signed_angle, current.altitude});
    return types::MovementResult{true, {}};
}

// Computes new x,y from heading + distance, checks collision, updates GPS.
types::MovementResult MockMovement::advance(PhysicalLength distance) {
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

    const auto collision = checkCollision(hidden_map_, new_pos, drone_config_.radius);
    if (!collision.empty()) {
        return types::MovementResult{false, "advance failed: " + collision};
    }

    gps_.setPosition(new_pos);
    return types::MovementResult{true, {}};
}

// Updates z position by distance, checks collision.
types::MovementResult MockMovement::elevate(PhysicalLength distance) {
    const Position3D pos = gps_.position();

    const Position3D new_pos{
        pos.x,
        pos.y,
        pos.z + distance.force_numerical_value_in(cm) * z_extent[cm],
    };

    const auto collision = checkCollision(hidden_map_, new_pos, drone_config_.radius);
    if (!collision.empty()) {
        return types::MovementResult{false, "elevate failed: " + collision};
    }

    gps_.setPosition(new_pos);
    return types::MovementResult{true, {}};
}

} // namespace drone_mapper
