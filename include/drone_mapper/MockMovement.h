#pragma once

#include <drone_mapper/IDroneMovement.h>
#include <drone_mapper/IMap3D.h>
#include <drone_mapper/MockGPS.h>

#include <array>
#include <set>
#include <string>

namespace drone_mapper {
// Optional implementation for the
class MockMovement final : public IDroneMovement {
public:
    // `output_resolution` is the belief map's own resolution - see
    // checkPointCollision's header comment for why MockMovement needs to
    // know it: the algorithm's own safety margin is derived from whichever
    // resolution its belief map uses, and if that's finer than
    // hidden_map's, MockMovement must tighten its own margin to match, or a
    // move the algorithm correctly judged safe (by its own map's margin)
    // can still be rejected here for a discretization reason that map never
    // had the resolution to see coming.
    MockMovement(MockGPS& gps, const IMap3D& hidden_map, types::DroneConfigData drone_config,
                PhysicalLength output_resolution);

    types::MovementResult rotate(types::RotationDirection direction, HorizontalAngle angle) override;
    types::MovementResult advance(PhysicalLength distance) override;
    types::MovementResult elevate(PhysicalLength distance) override;

private:
    MockGPS& gps_;
    const IMap3D& hidden_map_;
    types::DroneConfigData drone_config_;
    PhysicalLength output_resolution_;

    // Minkowski-sum-style cache: grid cell indices (hidden_map_'s own grid)
    // where *every* point in the cell is guaranteed collision-free for this
    // drone's radius, not just the cell's center. hidden_map_ is the hidden
    // ground-truth map, fixed for the whole mission (unlike the belief maps
    // the mapping algorithms cache against, nothing here can ever change),
    // so once a cell qualifies it stays cached forever with no invalidation
    // concern at all. See checkPointCollision's comment for why a plain
    // cellIndex(query point) cache would be unsound here (queries are
    // arbitrary continuous points along a flight path, not just cell
    // centers) and how the conservative margin fixes that.
    mutable std::set<std::array<long, 3>> known_safe_cells_{};

    [[nodiscard]] std::array<long, 3> cellIndex(const Position3D& pos) const;
    [[nodiscard]] Position3D cellCenter(const std::array<long, 3>& index) const;

    // Returns empty string if no collision, or a description of what was
    // hit. True continuous sphere-vs-AABB geometric test against
    // hidden_map_, using this drone's own radius - see .cpp for the
    // conservative-margin caching layered on top.
    [[nodiscard]] std::string checkPointCollision(const Position3D& pos) const;
    [[nodiscard]] std::string checkCollision(const Position3D& start, const Position3D& end) const;
};

} // namespace drone_mapper
