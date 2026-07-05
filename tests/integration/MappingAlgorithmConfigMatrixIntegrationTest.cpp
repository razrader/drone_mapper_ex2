#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/io/YamlParser.h>

#include <tests/support/MappingPipelineHarness.h>
#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <vector>

// Integration test #1's config-matrix counterpart: the three real bugs found
// while benchmarking MappingAlgorithmImpl last session (self-adjacent
// hazard, resolution-margin mismatch, horizontal-before-vertical deadlock)
// were each config-dependent and only surfaced with a specific combination
// of drone radius, lidar range, spawn location, and output-resolution
// relationship - none were caught by RealAlgorithmIntegrationTest.cpp's
// single hand-picked scenario. This drives the *real* pipeline (real
// MockGPS/MockMovement/MockLidar/DroneControlImpl/MissionControlImpl/
// SimulationRunImpl, via MappingPipelineHarness) across a deliberate cross
// section of that space instead.
//
// A plain loop with SCOPED_TRACE, not TEST_P: this project's gtest filter
// convention (`--gtest_filter=Integration.*`, see the assignment spec) needs
// every test here to land in the literal `Integration` suite, and gtest
// refuses to mix plain TEST() (used by every other file under
// tests/integration/) with TEST_P's named-fixture tests under the same
// suite name. A loop keeps this file consistent with the existing files
// without having to convert all of them to TEST_F.

namespace drone_mapper {
namespace {

// tests/integration/MappingAlgorithmConfigMatrixIntegrationTest.cpp -> tests/integration -> tests -> repo root.
std::filesystem::path repoRoot() {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
}

types::DroneConfigData loadDroneFixture(const char* filename) {
    return io::YamlParser::loadDroneConfig(repoRoot() / "inputs" / "drone" / filename);
}

types::LidarConfigData loadLidarFixture(const char* filename) {
    return io::YamlParser::loadLidarConfig(repoRoot() / "inputs" / "lidar" / filename);
}

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kRoomCells = 20; // 200cm cube.

// A hollow room: Occupied shell at the boundary, Empty interior - real
// obstacles near the drone, not just an open void. Mirrors
// MappingAlgorithmOffGridSpawnRegressionTest.cpp's topology.
std::unique_ptr<Map3DImpl> makeHollowRoom() {
    auto map = test_support::makeSyntheticMap(kRoomCells, kRoomCells, kRoomCells, kResolutionCm * cm,
                                              types::VoxelOccupancy::Empty);
    for (std::size_t i = 0; i < kRoomCells; ++i) {
        for (std::size_t j = 0; j < kRoomCells; ++j) {
            for (const std::size_t k : {std::size_t{0}, kRoomCells - 1}) {
                const double c0 = (static_cast<double>(i) + 0.5) * kResolutionCm;
                const double c1 = (static_cast<double>(j) + 0.5) * kResolutionCm;
                const double c2 = (static_cast<double>(k) + 0.5) * kResolutionCm;
                map->set(Position3D{c0 * x_extent[cm], c1 * y_extent[cm], c2 * z_extent[cm]},
                        types::VoxelOccupancy::Occupied);
                map->set(Position3D{c0 * x_extent[cm], c2 * y_extent[cm], c1 * z_extent[cm]},
                        types::VoxelOccupancy::Occupied);
                map->set(Position3D{c2 * x_extent[cm], c0 * y_extent[cm], c1 * z_extent[cm]},
                        types::VoxelOccupancy::Occupied);
            }
        }
    }
    return map;
}

types::MissionConfigData makeMission(double output_resolution_factor) {
    const double side_cm = static_cast<double>(kRoomCells) * kResolutionCm;
    types::MissionConfigData mission;
    mission.max_steps = 1500;
    mission.gps_resolution = kResolutionCm * cm;
    mission.output_mapping_resolution_factor = output_resolution_factor;
    mission.mission_bounds = types::MappingBounds{
        0.0 * x_extent[cm], side_cm * x_extent[cm], 0.0 * y_extent[cm],
        side_cm * y_extent[cm], 0.0 * z_extent[cm], side_cm * z_extent[cm],
    };
    return mission;
}

struct SpawnCase {
    std::string name;
    Position3D position;
};

std::vector<SpawnCase> spawnMatrix() {
    const std::size_t mid_index = kRoomCells / 2;
    const double boundary_cm = static_cast<double>(mid_index) * kResolutionCm; // exact resolution multiple.
    const double center_cm = boundary_cm + kResolutionCm / 2.0;               // true cell center.
    return {
        // A cell center, well clear of the walls.
        {"CenterCell", Position3D{center_cm * x_extent[cm], center_cm * y_extent[cm], center_cm * z_extent[cm]}},
        // An exact resolution multiple - a grid cell *boundary*, not a
        // center (see MappingAlgorithmOffGridSpawnRegressionTest.cpp for
        // why this specific shape mattered).
        {"OnGridBoundary",
         Position3D{boundary_cm * x_extent[cm], boundary_cm * y_extent[cm], boundary_cm * z_extent[cm]}},
        // Close to the mission floor - the horizontal-before-vertical
        // deadlock's shape - but with genuine clearance for the largest
        // drone in droneLidarMatrix() (drone_large, radius 7.5cm): the floor
        // shell occupies real z in [0, kResolutionCm), so a spawn has to
        // clear kResolutionCm + radius to avoid the drone's own collision
        // sphere overlapping the floor before it ever moves. 2 resolution
        // units up clears drone_large with a couple cm to spare.
        {"NearFloor",
         Position3D{center_cm * x_extent[cm], center_cm * y_extent[cm], (2.0 * kResolutionCm) * z_extent[cm]}},
    };
}

struct DroneLidarCase {
    std::string name;
    types::DroneConfigData drone;
    types::LidarConfigData lidar;
};

// Only the two cross-combinations (not the full 2x2): this test drives the
// real pipeline end to end per case, which is expensive, and the
// same-axis pairs (DroneSmall_LidarShort/DroneLarge_LidarLong) add the least
// marginal coverage over these two - the component-level MappingAlgorithm
// matrix in tests/components/MappingAlgorithmTest.cpp already covers the
// full drone/lidar cross product cheaply (algorithm alone, no real
// MockMovement/MockLidar in the loop).
std::vector<DroneLidarCase> droneLidarMatrix() {
    return {
        {"DroneSmall_LidarLong", loadDroneFixture("drone_small.yaml"), loadLidarFixture("lidar_long.yaml")},
        {"DroneLarge_LidarShort", loadDroneFixture("drone_large.yaml"), loadLidarFixture("lidar_short.yaml")},
    };
}

struct ResolutionCase {
    std::string name;
    double output_factor; // fed into MissionConfigData::output_mapping_resolution_factor.
};

std::vector<ResolutionCase> resolutionMatrix() {
    return {
        {"EqualToTruth", 1.0},  // output_mapping_resolution_factor=1 * gps_resolution == truth resolution.
        {"FinerThanTruth", 0.5}, // half the truth resolution - exercises the resolution-margin-mismatch fix.
    };
}

TEST(Integration, ConfigMatrixNeverEndsInErrorAcrossDroneLidarSpawnAndResolutionCombinations) {
    std::size_t case_index = 0;
    for (const auto& drone_lidar : droneLidarMatrix()) {
        for (const auto& spawn : spawnMatrix()) {
            for (const auto& resolution : resolutionMatrix()) {
                SCOPED_TRACE(testing::Message() << "case=" << drone_lidar.name << "/" << spawn.name << "/"
                                                << resolution.name);
                const auto mission = makeMission(resolution.output_factor);
                auto hidden_map = makeHollowRoom();
                const double requested_res_cm = mission.gps_resolution.force_numerical_value_in(cm) *
                                               mission.output_mapping_resolution_factor;
                const PhysicalLength output_resolution = requested_res_cm * cm;
                auto output_map = test_support::makeSyntheticMap(
                    static_cast<std::size_t>(kRoomCells * kResolutionCm / requested_res_cm),
                    static_cast<std::size_t>(kRoomCells * kResolutionCm / requested_res_cm),
                    static_cast<std::size_t>(kRoomCells * kResolutionCm / requested_res_cm), output_resolution,
                    types::VoxelOccupancy::Unmapped);

                const auto output_dir = std::filesystem::temp_directory_path() /
                                       "drone_mapper_config_matrix_integration_test" /
                                       std::to_string(case_index++);
                std::filesystem::remove_all(output_dir);
                std::filesystem::create_directories(output_dir);

                const auto outcome = test_support::runMappingPipeline(
                    std::move(hidden_map), std::move(output_map), mission, drone_lidar.drone, drone_lidar.lidar,
                    spawn.position, 0.0 * horizontal_angle[deg], output_resolution, output_dir / "output.npy");

                if (outcome.status == types::MissionRunStatus::Error) {
                    for (const auto& err : outcome.errors) {
                        ADD_FAILURE() << "mission ended in Error: " << err.code << " - " << err.message;
                    }
                }
                EXPECT_NE(outcome.status, types::MissionRunStatus::Error);
                EXPECT_GE(outcome.score, 0.0);
            }
        }
    }
}

} // namespace
} // namespace drone_mapper
