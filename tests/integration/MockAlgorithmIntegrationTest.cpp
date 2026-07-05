#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/MissionControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>
#include <drone_mapper/SimulationRunImpl.h>

#include <tests/support/MockMappingAlgorithm.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <filesystem>

// Integration test #2 (spec: "Integration test of all components, but with
// a mock algorithm"): same real components as the production factory wires
// up (MockGPS/MockMovement/MockLidar/DroneControlImpl/MissionControlImpl/
// SimulationRunImpl over real Map3DImpl maps) but with MappingAlgorithmImpl
// swapped for the deterministic MockMappingAlgorithm - that swap only ever
// happens in tests, never in the production factory, so this graph is
// necessarily built by hand rather than through SimulationRunFactoryImpl.

namespace drone_mapper {
namespace {

std::filesystem::path repoRoot() {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
}

TEST(Integration, MockAlgorithmDrivesFullPipelineToCompletion) {
    types::SimulationConfigData simulation;
    simulation.map_filename = repoRoot() / "data_maps" / "single_voxel_x2_y4_z2.npy";
    simulation.map_resolution = 10.0 * cm;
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
    types::LidarConfigData lidar_config{5.0 * cm, 40.0 * cm, 1.0 * cm, 3};

    auto hidden_npy = std::make_shared<NpyArray>();
    const auto load_err = hidden_npy->LoadNPY(simulation.map_filename.string());
    ASSERT_EQ(load_err, nullptr) << "failed to load fixture map";
    const auto& shape = hidden_npy->Shape();
    const double res = simulation.map_resolution.force_numerical_value_in(cm);
    const types::MapConfig hidden_config{
        types::MappingBounds{
            0.0 * x_extent[cm], static_cast<double>(shape[0]) * res * x_extent[cm],
            0.0 * y_extent[cm], static_cast<double>(shape[1]) * res * y_extent[cm],
            0.0 * z_extent[cm], static_cast<double>(shape[2]) * res * z_extent[cm],
        },
        Position3D{},
        simulation.map_resolution,
    };
    auto hidden_map = std::make_unique<Map3DImpl>(std::move(hidden_npy), hidden_config);

    const auto& mb = mission.mission_bounds;
    const auto sx = static_cast<std::size_t>((mb.max_x - mb.min_x).force_numerical_value_in(cm) / res);
    const auto sy = static_cast<std::size_t>((mb.max_y - mb.min_y).force_numerical_value_in(cm) / res);
    const auto sz = static_cast<std::size_t>((mb.max_height - mb.min_height).force_numerical_value_in(cm) / res);
    auto output_npy = std::make_shared<NpyArray>(NpyArray::shape_t{sx, sy, sz}, std::size_t{1}, 'u');
    output_npy->Allocate();
    std::memset(output_npy->Data(), static_cast<uint8_t>(static_cast<int8_t>(types::VoxelOccupancy::Unmapped)),
               output_npy->SizeBytes());
    const types::MapConfig output_config{mb, Position3D{}, simulation.map_resolution};
    auto output_map = std::make_unique<Map3DImpl>(std::move(output_npy), output_config);

    auto gps = std::make_unique<MockGPS>(simulation.initial_drone_position,
                                         Orientation{simulation.initial_angle, 0.0 * altitude_angle[deg]},
                                         mission.gps_resolution);
    auto movement = std::make_unique<MockMovement>(*gps, *hidden_map, drone, simulation.map_resolution);
    auto lidar = std::make_unique<MockLidar>(lidar_config, *hidden_map, *gps);
    auto mapping_algorithm = std::make_unique<test_support::MockMappingAlgorithm>(mission, lidar_config, drone, *output_map);
    auto drone_control = std::make_unique<DroneControlImpl>(
        drone, mission, *lidar, *gps, *movement, *output_map, *mapping_algorithm);

    const auto output_dir = std::filesystem::temp_directory_path() / "drone_mapper_integration_test_mock";
    std::filesystem::remove_all(output_dir);
    std::filesystem::create_directories(output_dir);
    const auto output_file = output_dir / "mock_algorithm_output.npy";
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
    // MockMappingAlgorithm always finishes in exactly 10 steps by design.
    EXPECT_EQ(result.mission_results.front().status, types::MissionRunStatus::Completed);
    EXPECT_EQ(result.mission_results.front().steps, 10u);
    EXPECT_GE(result.mission_score, 0.0);
    EXPECT_TRUE(std::filesystem::exists(output_file));
}

} // namespace
} // namespace drone_mapper
