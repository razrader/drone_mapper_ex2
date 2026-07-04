#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <limits>

// Component test for MockLidar (spec explicitly calls this out: "even though
// this is a mock ... we want to have tests that verify its correct
// implementation"). Reference bug from the review guideline's own worked
// example: a beam that only travels 2/3 of z_max - covered here by
// ObstacleAtExactZMaxIsHit.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kMapCells = 30; // 300cm cube - comfortably covers z_max below.

types::LidarConfigData makeLidarConfig(std::size_t fov_circles = 1) {
    return types::LidarConfigData{20.0 * cm, 120.0 * cm, 2.5 * cm, fov_circles};
}

std::unique_ptr<Map3DImpl> makeEmptyMap() {
    return test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells, kResolutionCm * cm);
}

Orientation east() {
    return Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]};
}

Orientation south() {
    return Orientation{90.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]};
}

TEST(MockLidar, ConfigReturnsExactlyInjectedConfig) {
    const auto map = makeEmptyMap();
    const auto lidar_config = makeLidarConfig();
    MockGPS gps(Position3D{}, east(), 10.0 * cm);
    MockLidar lidar(lidar_config, *map, gps);

    const auto returned = lidar.config();
    EXPECT_EQ(returned.z_min, lidar_config.z_min);
    EXPECT_EQ(returned.z_max, lidar_config.z_max);
    EXPECT_EQ(returned.d, lidar_config.d);
    EXPECT_EQ(returned.fov_circles, lidar_config.fov_circles);
}

TEST(MockLidar, ZeroFovCirclesReturnsEmptyScan) {
    const auto map = makeEmptyMap();
    MockGPS gps(Position3D{}, east(), 10.0 * cm);
    MockLidar lidar(makeLidarConfig(/*fov_circles=*/0), *map, gps);

    EXPECT_TRUE(lidar.scan(east()).empty());
}

TEST(MockLidar, ScanBeamCountMatchesFovCircleGeometry) {
    // beams_on_circle(k) = 4^k; total = 1 (center) + 4^1 + 4^2 for fov_circles=3.
    const auto map = makeEmptyMap();
    MockGPS gps(Position3D{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]}, east(), 10.0 * cm);
    MockLidar lidar(makeLidarConfig(/*fov_circles=*/3), *map, gps);

    const auto result = lidar.scan(east());
    EXPECT_EQ(result.size(), std::size_t{1 + 4 + 16});
}

TEST(MockLidar, MissingObstacleReturnsMaxDistance) {
    const auto map = makeEmptyMap(); // all Empty out to the map edge, well past z_max.
    MockGPS gps(Position3D{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]}, east(), 10.0 * cm);
    MockLidar lidar(makeLidarConfig(), *map, gps);

    const auto result = lidar.scan(east());
    ASSERT_FALSE(result.empty());
    EXPECT_EQ(result.front().distance.force_numerical_value_in(cm), std::numeric_limits<double>::max());
}

TEST(MockLidar, ObstacleWithinRangeReportsCorrectDistance) {
    auto map = makeEmptyMap();
    // Drone at world (150,150,150); occupy the voxel 50cm east (voxel index 20 on x).
    map->set(Position3D{200.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]},
             types::VoxelOccupancy::Occupied);
    MockGPS gps(Position3D{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]}, east(), 10.0 * cm);
    MockLidar lidar(makeLidarConfig(), *map, gps);

    const auto result = lidar.scan(east());
    ASSERT_FALSE(result.empty());
    // step = 0.1*resolution = 1cm, so the reported first-hit distance should
    // land within one step of the true 50cm gap.
    EXPECT_NEAR(result.front().distance.force_numerical_value_in(cm), 50.0, 1.0);
}

TEST(MockLidar, ObstacleAtExactZMaxIsHit) {
    auto map = makeEmptyMap();
    const auto lidar_config = makeLidarConfig();
    const double z_max_cm = lidar_config.z_max.force_numerical_value_in(cm);
    map->set(Position3D{(150.0 + z_max_cm) * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]},
             types::VoxelOccupancy::Occupied);
    MockGPS gps(Position3D{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]}, east(), 10.0 * cm);
    MockLidar lidar(lidar_config, *map, gps);

    const auto result = lidar.scan(east());
    ASSERT_FALSE(result.empty());
    EXPECT_NEAR(result.front().distance.force_numerical_value_in(cm), z_max_cm, 1.0);
}

TEST(MockLidar, ObstacleCloserThanZMinReportsZero) {
    auto map = makeEmptyMap();
    // z_min is 20cm; place the obstacle only 10cm from the drone.
    map->set(Position3D{160.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]},
             types::VoxelOccupancy::Occupied);
    MockGPS gps(Position3D{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]}, east(), 10.0 * cm);
    MockLidar lidar(makeLidarConfig(), *map, gps);

    const auto result = lidar.scan(east());
    ASSERT_FALSE(result.empty());
    EXPECT_EQ(result.front().distance.force_numerical_value_in(cm), 0.0);
}

TEST(MockLidar, CenterBeamAnglesAreRelativeNotAbsolute) {
    // MockLidar combines scan_orientation with GPS heading internally to aim
    // the beam, but the LidarHit it returns must still carry the *relative*
    // orientation it was asked to scan at index [0] - not the absolute one.
    auto map = makeEmptyMap();
    map->set(Position3D{150.0 * x_extent[cm], 250.0 * y_extent[cm], 150.0 * z_extent[cm]},
             types::VoxelOccupancy::Occupied);
    MockGPS gps(Position3D{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]}, south(), 10.0 * cm);
    MockLidar lidar(makeLidarConfig(), *map, gps);

    const auto result = lidar.scan(east()); // relative "straight ahead" == heading (south) in absolute terms.
    ASSERT_FALSE(result.empty());
    EXPECT_EQ(result.front().angle.horizontal, east().horizontal);
    EXPECT_NEAR(result.front().distance.force_numerical_value_in(cm), 100.0, 1.0);
}

} // namespace
} // namespace drone_mapper
