#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/MissionControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>
#include <drone_mapper/SimpleFrontierMappingAlgorithmImpl.h>
#include <drone_mapper/SimulationRunImpl.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <filesystem>

// Regression test for a real collision bug found while benchmarking
// SimpleFrontierMappingAlgorithmImpl against drone_large/house_mission_lower:
// the drone's spawn position sat on an exact resolution multiple (a grid
// cell *boundary*, not a center), and with a comparatively large radius the
// algorithm's original single-axis-only waypoint logic ignored the small
// residual off-axis offset and walked straight into an actually-occupied
// voxel. This test drives the full real pipeline (real MockMovement, not a
// hand-checked belief map) with the same off-center-spawn + large-radius
// shape that exposed it, and asserts the mission never ends in Error.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kRoomCells = 30; // 300cm cube.

TEST(Integration, SimpleFrontierAlgorithmNeverCollidesFromAnOffGridCenterSpawn) {
    // A hollow room: Occupied shell at the boundary, Empty interior - real
    // obstacles for the drone to navigate near, not just an open void.
    auto hidden_map = test_support::makeSyntheticMap(kRoomCells, kRoomCells, kRoomCells, kResolutionCm * cm,
                                                     types::VoxelOccupancy::Empty);
    for (std::size_t i = 0; i < kRoomCells; ++i) {
        for (std::size_t j = 0; j < kRoomCells; ++j) {
            for (const std::size_t k : {std::size_t{0}, kRoomCells - 1}) {
                const double c0 = (static_cast<double>(i) + 0.5) * kResolutionCm;
                const double c1 = (static_cast<double>(j) + 0.5) * kResolutionCm;
                const double c2 = (static_cast<double>(k) + 0.5) * kResolutionCm;
                hidden_map->set(Position3D{c0 * x_extent[cm], c1 * y_extent[cm], c2 * z_extent[cm]},
                                types::VoxelOccupancy::Occupied);
                hidden_map->set(Position3D{c0 * x_extent[cm], c2 * y_extent[cm], c1 * z_extent[cm]},
                                types::VoxelOccupancy::Occupied);
                hidden_map->set(Position3D{c2 * x_extent[cm], c0 * y_extent[cm], c1 * z_extent[cm]},
                                types::VoxelOccupancy::Occupied);
            }
        }
    }

    const double side_cm = static_cast<double>(kRoomCells) * kResolutionCm;
    types::MissionConfigData mission;
    mission.max_steps = 3000;
    mission.gps_resolution = kResolutionCm * cm;
    mission.output_mapping_resolution_factor = 1.0;
    mission.mission_bounds = types::MappingBounds{
        0.0 * x_extent[cm], side_cm * x_extent[cm], 0.0 * y_extent[cm],
        side_cm * y_extent[cm], 0.0 * z_extent[cm], side_cm * z_extent[cm],
    };

    // Radius comparatively large relative to resolution (check_r = 7+5=12cm,
    // spanning more than one grid cell) - the shape that exposed the bug.
    // Spawned deliberately on an exact resolution multiple (150cm = 15 *
    // 10cm), i.e. a cell *boundary*, never a cell center.
    types::DroneConfigData drone{7.0 * cm, 45.0 * horizontal_angle[deg], 30.0 * cm, 30.0 * cm};
    types::LidarConfigData lidar_config{20.0 * cm, 100.0 * cm, 2.5 * cm, 3};
    const Position3D spawn{150.0 * x_extent[cm], 150.0 * y_extent[cm], 150.0 * z_extent[cm]};

    auto output_map = test_support::makeSyntheticMap(kRoomCells, kRoomCells, kRoomCells, kResolutionCm * cm,
                                                      types::VoxelOccupancy::Unmapped);

    auto gps = std::make_unique<MockGPS>(spawn, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]},
                                         mission.gps_resolution);
    auto movement = std::make_unique<MockMovement>(*gps, *hidden_map, drone);
    auto lidar = std::make_unique<MockLidar>(lidar_config, *hidden_map, *gps);
    auto mapping_algorithm =
        std::make_unique<SimpleFrontierMappingAlgorithmImpl>(mission, lidar_config, drone, *output_map);
    auto drone_control = std::make_unique<DroneControlImpl>(
        drone, mission, *lidar, *gps, *movement, *output_map, *mapping_algorithm);

    const auto output_dir = std::filesystem::temp_directory_path() / "drone_mapper_simple_frontier_offcenter_test";
    std::filesystem::remove_all(output_dir);
    std::filesystem::create_directories(output_dir);
    const auto output_file = output_dir / "output.npy";
    types::SimulationConfigData simulation;
    simulation.map_filename = "unused_for_this_test.npy";
    simulation.map_resolution = kResolutionCm * cm;
    simulation.initial_drone_position = spawn;
    simulation.initial_angle = 0.0 * horizontal_angle[deg];
    auto mission_control = std::make_unique<MissionControlImpl>(
        mission, drone, *hidden_map, *output_map, *drone_control, output_file);

    SimulationRunImpl run(std::move(hidden_map), std::move(output_map), std::move(gps), std::move(movement),
                         std::move(lidar), std::move(mapping_algorithm), std::move(drone_control),
                         std::move(mission_control), simulation, mission, output_file);

    const auto start = std::chrono::steady_clock::now();
    const auto result = run.run();
    const auto elapsed = std::chrono::steady_clock::now() - start;

    EXPECT_LT(elapsed, std::chrono::minutes(1));
    ASSERT_EQ(result.mission_results.size(), 1u);
    const auto& mr = result.mission_results.front();
    if (mr.status == types::MissionRunStatus::Error) {
        ASSERT_FALSE(mr.errors.empty());
        ADD_FAILURE() << "mission ended in Error: " << mr.errors.front().code << " - " << mr.errors.front().message;
    }
    EXPECT_NE(mr.status, types::MissionRunStatus::Error);
}

} // namespace
} // namespace drone_mapper
