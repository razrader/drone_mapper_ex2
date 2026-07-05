#include <drone_mapper/ScanResultToVoxels.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <limits>

// Component test for ScanResultToVoxels - unmodified skeleton-provided code
// (confirmed via `git log --follow`: identical to the initial commit),
// exercised so far only indirectly through DroneControlTest's fakes and the
// integration tests' real pipelines, never against its own documented
// contract in isolation: which observation state (Occupied/Empty/
// PotentiallyOccupied) each of the three LidarHit shapes (normal hit, miss,
// too-close/zero-distance) produces, the "stronger evidence wins" priority
// rule for conflicting writes to the same voxel, and the out-of-bounds
// fallback (silent no-op, not a crash).

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kGridSide = 20; // 200cm cube.

std::unique_ptr<Map3DImpl> makeMap() {
    return test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                          types::VoxelOccupancy::Unmapped);
}

Position3D pointAlongX(const Position3D& origin, double distance_cm) {
    return Position3D{origin.x + distance_cm * x_extent[cm], origin.y, origin.z};
}

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{20.0 * cm, 100.0 * cm, 2.5 * cm, 3};
}

// A beam pointing straight along +x in world space: zero relative angle
// combined with zero drone heading.
types::LidarHit hitAt(PhysicalLength distance) {
    return types::LidarHit{distance, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}};
}

TEST(ScanResultToVoxels, OutOfBoundsScanOriginIsASilentNoOp) {
    auto map = makeMap();
    const Position3D outside_origin{-1000.0 * x_extent[cm], -1000.0 * y_extent[cm], -1000.0 * z_extent[cm]};

    EXPECT_NO_THROW(ScanResultToVoxels::applyToMap(*map, outside_origin, Orientation{}, {hitAt(50.0 * cm)},
                                                  makeLidarConfig()));

    for (double d = 0.0; d < 90.0; d += 10.0) { // stay within the 200cm map from x=100.
        ASSERT_EQ(map->atVoxel(pointAlongX(Position3D{100.0 * x_extent[cm], 100.0 * y_extent[cm],
                                                       100.0 * z_extent[cm]},
                                           d)),
                 types::VoxelOccupancy::Unmapped);
    }
}

// A normal hit proves the path up to the hit is Empty and the hit point
// itself is Occupied.
TEST(ScanResultToVoxels, NormalHitMarksThePathEmptyAndTheHitPointOccupied) {
    auto map = makeMap();
    const Position3D origin{50.0 * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    const PhysicalLength hit_distance = 60.0 * cm;

    ScanResultToVoxels::applyToMap(*map, origin, Orientation{}, {hitAt(hit_distance)}, makeLidarConfig());

    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 30.0)), types::VoxelOccupancy::Empty)
        << "a point well before the hit must be proven clear";
    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 60.0)), types::VoxelOccupancy::Occupied)
        << "the hit point itself must be marked Occupied";
    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 90.0)), types::VoxelOccupancy::Unmapped)
        << "nothing past the hit was observed by this beam";
}

// A miss (distance == max double) proves the entire measurable range is
// clear, all the way out to z_max.
TEST(ScanResultToVoxels, MissMarksTheEntireMeasurableRangeAsEmpty) {
    auto map = makeMap();
    const Position3D origin{20.0 * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    const auto lidar = makeLidarConfig();
    const auto miss = types::LidarHit{std::numeric_limits<double>::max() * cm,
                                      Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}};

    ScanResultToVoxels::applyToMap(*map, origin, Orientation{}, {miss}, lidar);

    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 5.0)), types::VoxelOccupancy::Empty);
    EXPECT_EQ(map->atVoxel(pointAlongX(origin, lidar.z_max.force_numerical_value_in(cm) - 5.0)),
             types::VoxelOccupancy::Empty);
}

// Distance 0 means the obstacle is closer than z_min, so the exact voxel is
// unknown - only "somewhere in [0, z_min]", hence PotentiallyOccupied rather
// than a confident Occupied or Empty.
TEST(ScanResultToVoxels, ZeroDistanceMarksTheNearSegmentAsPotentiallyOccupied) {
    auto map = makeMap();
    const Position3D origin{20.0 * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    const auto lidar = makeLidarConfig();

    ScanResultToVoxels::applyToMap(*map, origin, Orientation{}, {hitAt(0.0 * cm)}, lidar);

    EXPECT_EQ(map->atVoxel(pointAlongX(origin, lidar.z_min.force_numerical_value_in(cm) / 2.0)),
             types::VoxelOccupancy::PotentiallyOccupied);
    EXPECT_EQ(map->atVoxel(pointAlongX(origin, lidar.z_min.force_numerical_value_in(cm) + 10.0)),
             types::VoxelOccupancy::Unmapped)
        << "nothing past z_min was observed by a too-close reading";
}

// setIfStronger's evidence-priority rule (Occupied > Empty > PotentiallyOccupied
// > Unmapped/OutOfBounds): once a voxel is proven Occupied by one scan, a
// later, weaker observation of the same voxel (e.g. a miss sweeping through
// it from a different vantage) must never downgrade it back to Empty.
TEST(ScanResultToVoxels, OccupiedIsNeverDowngradedByALaterWeakerObservation) {
    auto map = makeMap();
    const Position3D origin{20.0 * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    const auto lidar = makeLidarConfig();

    ScanResultToVoxels::applyToMap(*map, origin, Orientation{}, {hitAt(60.0 * cm)}, lidar);
    ASSERT_EQ(map->atVoxel(pointAlongX(origin, 60.0)), types::VoxelOccupancy::Occupied);

    const auto miss = types::LidarHit{std::numeric_limits<double>::max() * cm,
                                      Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}};
    ScanResultToVoxels::applyToMap(*map, origin, Orientation{}, {miss}, lidar);

    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 60.0)), types::VoxelOccupancy::Occupied)
        << "a later miss sweeping through the same voxel must not erase the earlier hit";
}

// The drone's own heading is added to each hit's relative angle
// (absoluteBeamOrientation) - a 90 degree heading with a zero relative angle
// must sweep along +y, not +x.
TEST(ScanResultToVoxels, DroneHeadingRotatesTheBeamDirection) {
    auto map = makeMap();
    const Position3D origin{100.0 * x_extent[cm], 20.0 * y_extent[cm], 100.0 * z_extent[cm]};
    const Orientation heading{90.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]};

    ScanResultToVoxels::applyToMap(*map, origin, heading, {hitAt(60.0 * cm)}, makeLidarConfig());

    EXPECT_EQ(map->atVoxel(Position3D{origin.x, origin.y + 60.0 * cm, origin.z}), types::VoxelOccupancy::Occupied);
    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 60.0)), types::VoxelOccupancy::Unmapped)
        << "the +x direction was never actually swept once heading rotated the beam to +y";
}

// A beam that exits the map bounds partway through its sweep must stop
// there (markBeamSegment's isInBounds break), not wrap around or crash -
// cells beyond the boundary stay Unmapped.
TEST(ScanResultToVoxels, BeamStopsAtTheMapBoundaryWithoutCrashing) {
    auto map = makeMap();
    const double side_cm = static_cast<double>(kGridSide) * kResolutionCm;
    const Position3D origin{(side_cm - 5.0) * x_extent[cm], 100.0 * y_extent[cm], 100.0 * z_extent[cm]};
    const auto miss = types::LidarHit{std::numeric_limits<double>::max() * cm,
                                      Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}};

    EXPECT_NO_THROW(ScanResultToVoxels::applyToMap(*map, origin, Orientation{}, {miss}, makeLidarConfig()));
    EXPECT_EQ(map->atVoxel(pointAlongX(origin, 3.0)), types::VoxelOccupancy::Empty);
}

} // namespace
} // namespace drone_mapper
