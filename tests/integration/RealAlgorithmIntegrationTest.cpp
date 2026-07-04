#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>

// Integration test #1 (spec: "Integration test of all components, including
// your real algorithm implementation"): drives the actual production
// object graph - SimulationRunFactoryImpl wiring MappingAlgorithmImpl,
// MockGPS/MockMovement/MockLidar, DroneControlImpl and MissionControlImpl -
// end to end on a tiny real .npy fixture, exactly the "happy path" flow
// main() itself triggers via SimulationManager.

namespace drone_mapper {
namespace {

// tests/integration/RealAlgorithmIntegrationTest.cpp -> tests/integration -> tests -> repo root.
std::filesystem::path repoRoot() {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
}

TEST(Integration, RealAlgorithmCompletesSmallMapWithinOneMinute) {
    types::SimulationConfigData simulation;
    simulation.map_filename = repoRoot() / "data_maps" / "single_voxel_x2_y4_z2.npy";
    simulation.map_resolution = 10.0 * cm;
    simulation.map_offset = Position3D{};
    // Away from the map's single occupied voxel (world x20-29,y40-49,z20-29;
    // see scripts/test_map3d.cpp) and heading further away from it too.
    simulation.initial_drone_position = Position3D{40.0 * x_extent[cm], 10.0 * y_extent[cm], 25.0 * z_extent[cm]};
    simulation.initial_angle = 180.0 * horizontal_angle[deg];

    types::MissionConfigData mission;
    mission.max_steps = 5000;
    mission.gps_resolution = 10.0 * cm;
    mission.output_mapping_resolution_factor = 1.0;
    mission.mission_bounds = types::MappingBounds{
        0.0 * x_extent[cm], 50.0 * x_extent[cm],
        0.0 * y_extent[cm], 50.0 * y_extent[cm],
        0.0 * z_extent[cm], 50.0 * z_extent[cm],
    };

    types::DroneConfigData drone{2.0 * cm, 45.0 * horizontal_angle[deg], 10.0 * cm, 10.0 * cm};
    types::LidarConfigData lidar{5.0 * cm, 40.0 * cm, 1.0 * cm, 3};

    const auto output_dir = std::filesystem::temp_directory_path() / "drone_mapper_integration_test_real";
    std::filesystem::remove_all(output_dir);
    std::filesystem::create_directories(output_dir);

    SimulationRunFactoryImpl factory;
    const auto start = std::chrono::steady_clock::now();
    auto run = factory.create(simulation, mission, drone, lidar, output_dir);
    ASSERT_NE(run, nullptr);
    const auto result = run->run();
    const auto elapsed = std::chrono::steady_clock::now() - start;

    EXPECT_LT(elapsed, std::chrono::minutes(1));
    ASSERT_EQ(result.mission_results.size(), 1u);
    // Never crash, never exceed the step budget without at least making it to
    // MaxSteps cleanly - Error would mean an illegal move or a collision.
    EXPECT_NE(result.mission_results.front().status, types::MissionRunStatus::Error);
    EXPECT_GE(result.mission_score, 0.0);
    EXPECT_TRUE(std::filesystem::exists(result.output_map_file));
}

} // namespace
} // namespace drone_mapper
