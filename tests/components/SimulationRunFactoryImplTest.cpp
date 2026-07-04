#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <TinyNPY.h>

#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>

// Component test for SimulationRunFactoryImpl. Per the spec's error handling
// section, an invalid setup condition should be rejected immediately rather
// than surfacing later as a confusing runtime failure - this file covers the
// factory's own validation of the composition-level config it's handed,
// distinct from MissionControlImpl/DroneControlImpl's own per-step checks.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kMapCells = 10; // 100cm cube.

// Builds a small hidden-map .npy fixture, all Empty except one Occupied
// voxel at grid index (2,2,2), and saves it under `dir`. Returns the path.
std::filesystem::path writeHiddenMapFixture(const std::filesystem::path& dir) {
    NpyArray hidden_npy(NpyArray::shape_t{kMapCells, kMapCells, kMapCells}, std::size_t{1}, 'u');
    hidden_npy.Allocate();
    std::memset(hidden_npy.Data(), 0, hidden_npy.SizeBytes()); // 0 == Empty everywhere.
    auto* data = static_cast<uint8_t*>(hidden_npy.Data());
    data[(2 * kMapCells + 2) * kMapCells + 2] = 1; // 1 == Occupied, at grid index (2,2,2).

    const auto path = dir / "hidden_map.npy";
    const auto save_err = hidden_npy.SaveNPY(path.string());
    EXPECT_EQ(save_err, nullptr) << "failed to save fixture map";
    return path;
}

types::MissionConfigData makeMissionConfigWithResolution(double gps_resolution_cm, double output_factor) {
    types::MissionConfigData mission;
    mission.max_steps = 10;
    mission.gps_resolution = gps_resolution_cm * cm;
    mission.output_mapping_resolution_factor = output_factor;
    mission.mission_bounds = types::MappingBounds{
        0.0 * x_extent[cm], (kMapCells * kResolutionCm) * x_extent[cm],
        0.0 * y_extent[cm], (kMapCells * kResolutionCm) * y_extent[cm],
        0.0 * z_extent[cm], (kMapCells * kResolutionCm) * z_extent[cm],
    };
    return mission;
}

types::MissionConfigData makeMissionConfig() {
    return makeMissionConfigWithResolution(kResolutionCm, 1.0);
}

types::DroneConfigData makeDroneConfig() {
    return types::DroneConfigData{2.0 * cm, 45.0 * horizontal_angle[deg], 30.0 * cm, 30.0 * cm};
}

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{5.0 * cm, 40.0 * cm, 1.0 * cm, 3};
}

std::filesystem::path freshOutputDir(const std::string& test_name) {
    const auto dir = std::filesystem::temp_directory_path() / "drone_mapper_factory_test" / test_name;
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    return dir;
}

TEST(SimulationRunFactory, RejectsAnInitialDronePositionThatCollidesWithTheHiddenMap) {
    const auto dir = freshOutputDir("rejects_colliding_start");
    types::SimulationConfigData simulation;
    simulation.map_filename = writeHiddenMapFixture(dir);
    simulation.map_resolution = kResolutionCm * cm;
    // Exactly the center of the Occupied voxel at grid index (2,2,2).
    simulation.initial_drone_position = Position3D{25.0 * x_extent[cm], 25.0 * y_extent[cm], 25.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];

    SimulationRunFactoryImpl factory;
    try {
        [[maybe_unused]] auto run =
            factory.create(simulation, makeMissionConfig(), makeDroneConfig(), makeLidarConfig(), dir);
        FAIL() << "expected SimulationRunFactoryImpl::create to throw for a colliding start position";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("DRONE_HITS_OBSTACLE"), std::string::npos)
            << "actual message: " << e.what();
    }
}

TEST(SimulationRunFactory, AcceptsAnInitialDronePositionThatDoesNotCollide) {
    const auto dir = freshOutputDir("accepts_clear_start");
    types::SimulationConfigData simulation;
    simulation.map_filename = writeHiddenMapFixture(dir);
    simulation.map_resolution = kResolutionCm * cm;
    // Far from the Occupied voxel at grid index (2,2,2).
    simulation.initial_drone_position = Position3D{85.0 * x_extent[cm], 85.0 * y_extent[cm], 85.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];

    SimulationRunFactoryImpl factory;
    EXPECT_NO_THROW({
        [[maybe_unused]] auto run =
            factory.create(simulation, makeMissionConfig(), makeDroneConfig(), makeLidarConfig(), dir);
    });
}

// The four tests below exercise computeOutputResolution's actual decision by
// running the real factory + real algorithm to completion (small max_steps
// keeps this fast; MissionControlImpl saves the output map - and
// SimulationRunImpl reports output_map_config - regardless of terminal
// status) and reading back the resolution the factory actually chose.
types::SimulationResult runWithResolutionRequest(const std::string& test_name, double gps_resolution_cm,
                                                 double output_factor) {
    const auto dir = freshOutputDir(test_name);
    types::SimulationConfigData simulation;
    simulation.map_filename = writeHiddenMapFixture(dir);
    simulation.map_resolution = kResolutionCm * cm;
    simulation.initial_drone_position = Position3D{85.0 * x_extent[cm], 85.0 * y_extent[cm], 85.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];

    SimulationRunFactoryImpl factory;
    auto run = factory.create(simulation, makeMissionConfigWithResolution(gps_resolution_cm, output_factor),
                              makeDroneConfig(), makeLidarConfig(), dir);
    return run->run();
}

TEST(SimulationRunFactory, RejectsACoarserResolutionRequestEvenWhenItDividesCleanly) {
    // requested = 20cm, exactly 2x coarser than the 10cm truth map - a clean
    // ratio, but coarser requests are always denied regardless of
    // cleanliness (see computeOutputResolution's own comment: unlike finer,
    // a coarser cell can silently misrepresent real, known detail).
    const auto result = runWithResolutionRequest("coarser_clean", 20.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), kResolutionCm, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::Ignored);
}

TEST(SimulationRunFactory, RejectsAFinerResolutionRequestEvenWhenItDividesCleanly) {
    // requested = 5cm, an exact 2x subdivision of the 10cm truth map. Only an
    // exact match to the truth resolution is ever accepted now (see
    // computeOutputResolution's own comment for why finer requests were
    // closed off, not just coarser ones) - denied, falls back to the truth
    // resolution.
    const auto result = runWithResolutionRequest("finer_clean", 5.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), kResolutionCm, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::IgnoredTooSmall);
}

TEST(SimulationRunFactory, RejectsAFinerResolutionRequestThatDoesNotDivideTheTruthResolutionCleanly) {
    // requested = 3cm; not an exact match to the 10cm truth resolution
    // (and wouldn't divide it cleanly either) - denied, falls back to the
    // truth resolution.
    const auto result = runWithResolutionRequest("finer_uneven", 3.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), kResolutionCm, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::IgnoredTooSmall);
}

TEST(SimulationRunFactory, RejectsAnExtremelyFineResolutionRequest) {
    // requested = 10/64 cm: far from an exact match to the truth resolution
    // - denied, falls back to the truth resolution.
    const auto result = runWithResolutionRequest("finer_too_extreme", kResolutionCm / 64.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), kResolutionCm, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::IgnoredTooSmall);
}

} // namespace
} // namespace drone_mapper
