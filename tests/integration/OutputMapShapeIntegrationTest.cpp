#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <TinyNPY.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <filesystem>

// Integration test: runs the real production factory (SimulationRunFactoryImpl,
// wiring in the real MappingAlgorithmImpl - not a fake/mock) over an actual
// mission, and verifies the *saved output map file's* voxel shape genuinely
// matches what the mission's own boundaries imply at whatever resolution was
// actually applied. A prior bug in this area motivated pinning this down
// explicitly rather than trusting it implicitly: shape must be derived from
// the resolution that was actually accepted/applied (see
// SimulationRunFactoryImpl::computeOutputResolution's denial logic), not
// whatever was originally requested, and each axis must line up with its own
// boundary extent - a mission box is deliberately non-cubic here so an
// x/y/z axis mix-up would also be caught, not just an overall voxel count
// mismatch.

namespace drone_mapper {
namespace {

constexpr double kTruthResolutionCm = 10.0;
constexpr std::size_t kMapCells = 30; // 300cm cube hidden map.

std::filesystem::path writeHiddenMapFixture(const std::filesystem::path& dir) {
    NpyArray hidden_npy(NpyArray::shape_t{kMapCells, kMapCells, kMapCells}, std::size_t{1}, 'u');
    hidden_npy.Allocate();
    std::memset(hidden_npy.Data(), 0, hidden_npy.SizeBytes()); // 0 == Empty everywhere - safe to fly anywhere.

    const auto path = dir / "hidden_map.npy";
    const auto save_err = hidden_npy.SaveNPY(path.string());
    EXPECT_EQ(save_err, nullptr) << "failed to save fixture map";
    return path;
}

// Deliberately non-cubic (120 x 150 x 80 cm) and offset from the map's own
// origin, so a shape bug along any single axis, or an x/y/z mix-up, would
// show up as a mismatch rather than accidentally cancelling out.
types::MappingBounds missionBoundaries() {
    return types::MappingBounds{
        20.0 * x_extent[cm], 140.0 * x_extent[cm],
        30.0 * y_extent[cm], 180.0 * y_extent[cm],
        10.0 * z_extent[cm], 90.0 * z_extent[cm],
    };
}

types::DroneConfigData makeDroneConfig() {
    return types::DroneConfigData{2.0 * cm, 45.0 * horizontal_angle[deg], 30.0 * cm, 30.0 * cm};
}

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{20.0 * cm, 80.0 * cm, 2.5 * cm, 3};
}

std::filesystem::path freshOutputDir(const std::string& test_name) {
    const auto dir = std::filesystem::temp_directory_path() / "drone_mapper_output_shape_test" / test_name;
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    return dir;
}

// Ceil-divides each boundary axis by `resolution_cm`, matching
// SimulationRunFactoryImpl's own shape computation - the independent
// expectation this test checks the real factory's output against.
NpyArray::shape_t expectedShape(const types::MappingBounds& mb, double resolution_cm) {
    return NpyArray::shape_t{
        static_cast<std::size_t>(std::ceil((mb.max_x - mb.min_x).force_numerical_value_in(cm) / resolution_cm)),
        static_cast<std::size_t>(std::ceil((mb.max_y - mb.min_y).force_numerical_value_in(cm) / resolution_cm)),
        static_cast<std::size_t>(
            std::ceil((mb.max_height - mb.min_height).force_numerical_value_in(cm) / resolution_cm)),
    };
}

// Runs the real factory + real algorithm over one mission and returns the
// saved output map's actual on-disk shape, without requiring the mission to
// fully complete - MissionControlImpl::runMission saves the output map
// unconditionally (Completed, MaxSteps, or Error), so a small max_steps
// keeps this test fast regardless of mapping quality.
NpyArray::shape_t runAndLoadOutputShape(const std::string& test_name, double gps_resolution_cm,
                                        double output_resolution_factor) {
    const auto dir = freshOutputDir(test_name);
    types::SimulationConfigData simulation;
    simulation.map_filename = writeHiddenMapFixture(dir);
    simulation.map_resolution = kTruthResolutionCm * cm;
    simulation.initial_drone_position = Position3D{80.0 * x_extent[cm], 100.0 * y_extent[cm], 50.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];

    types::MissionConfigData mission;
    mission.max_steps = 30;
    mission.gps_resolution = gps_resolution_cm * cm;
    mission.output_mapping_resolution_factor = output_resolution_factor;
    mission.mission_bounds = missionBoundaries();

    SimulationRunFactoryImpl factory;
    auto run = factory.create(simulation, mission, makeDroneConfig(), makeLidarConfig(), dir);
    const auto result = run->run();

    NpyArray reloaded;
    const auto load_err = reloaded.LoadNPY(result.output_map_file.string());
    EXPECT_EQ(load_err, nullptr) << "failed to reload saved output map";

    // Cross-check the reported config against the mission's own declared
    // boundaries too, not just the file's raw shape.
    EXPECT_EQ(result.output_map_config.boundaries.min_x, mission.mission_bounds.min_x);
    EXPECT_EQ(result.output_map_config.boundaries.max_x, mission.mission_bounds.max_x);
    EXPECT_EQ(result.output_map_config.boundaries.min_y, mission.mission_bounds.min_y);
    EXPECT_EQ(result.output_map_config.boundaries.max_y, mission.mission_bounds.max_y);
    EXPECT_EQ(result.output_map_config.boundaries.min_height, mission.mission_bounds.min_height);
    EXPECT_EQ(result.output_map_config.boundaries.max_height, mission.mission_bounds.max_height);

    return reloaded.Shape();
}

TEST(Integration, OutputMapShapeMatchesMissionBoundariesAtAcceptedResolution) {
    // gps_resolution == truth resolution, factor 1 - requested resolution is
    // accepted outright, so the output resolution is simply 10cm.
    const auto shape = runAndLoadOutputShape("accepted", kTruthResolutionCm, 1.0);
    const auto expected = expectedShape(missionBoundaries(), kTruthResolutionCm);

    EXPECT_EQ(shape[0], expected[0]) << "x-axis voxel count";
    EXPECT_EQ(shape[1], expected[1]) << "y-axis voxel count";
    EXPECT_EQ(shape[2], expected[2]) << "z-axis voxel count";
}

TEST(Integration, OutputMapShapeMatchesMissionBoundariesWhenResolutionRequestIsIgnored) {
    // Requests 3cm against the 10cm truth map: finer, but 10/3 isn't an
    // integer, so computeOutputResolution denies it (IgnoredTooSmall, since
    // it doesn't divide the truth resolution cleanly - see that function's
    // own comment) and falls back to the truth resolution. (5cm would *not*
    // exercise this path anymore - it's an exact 2x subdivision, which the
    // current policy legitimately accepts; see SimulationRunFactoryImplTest.cpp
    // for that policy's own dedicated coverage.) The output map's actual
    // shape must reflect the 10cm fallback, not the originally-requested 3cm.
    const auto shape = runAndLoadOutputShape("ignored_too_small", 3.0, 1.0);
    const auto expected = expectedShape(missionBoundaries(), kTruthResolutionCm);

    EXPECT_EQ(shape[0], expected[0]) << "x-axis voxel count";
    EXPECT_EQ(shape[1], expected[1]) << "y-axis voxel count";
    EXPECT_EQ(shape[2], expected[2]) << "z-axis voxel count";
}

} // namespace
} // namespace drone_mapper
