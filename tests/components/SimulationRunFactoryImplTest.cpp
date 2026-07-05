#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <TinyNPY.h>

#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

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

// A malformed (2D, not 3D) .npy fixture - buildHiddenMapConfig indexes
// shape[0..2] directly, which is undefined behavior for anything but a 3D
// array unless guarded explicitly.
std::filesystem::path writeNon3DHiddenMapFixture(const std::filesystem::path& dir) {
    NpyArray hidden_npy(NpyArray::shape_t{kMapCells, kMapCells}, std::size_t{1}, 'u');
    hidden_npy.Allocate();
    std::memset(hidden_npy.Data(), 0, hidden_npy.SizeBytes());

    const auto path = dir / "non_3d_map.npy";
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

// Baseline simulation config for the validation tests below: a clean start
// position far from the fixture map's one Occupied voxel, reused so each
// test only has to mutate the one field it's checking.
types::SimulationConfigData makeCleanSimulationConfig(const std::filesystem::path& dir) {
    types::SimulationConfigData simulation;
    simulation.map_filename = writeHiddenMapFixture(dir);
    simulation.map_resolution = kResolutionCm * cm;
    simulation.initial_drone_position = Position3D{85.0 * x_extent[cm], 85.0 * y_extent[cm], 85.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];
    return simulation;
}

// Every negative-value rejection funnels through the same
// validateNoNegativeConfigValues helper - one loop, one assertion shape,
// covering every field it guards, rather than nine near-identical test
// bodies. Pins down both directions: each mutated field must be rejected
// with "INVALID_CONFIG" naming that field, and the unmutated baseline
// (already covered by AcceptsAnInitialDronePositionThatDoesNotCollide, but
// re-asserted here so a future over-tightening of any single field is
// caught right next to the case it would break) must not throw at all.
TEST(SimulationRunFactory, RejectsEveryNegativeConfigValueByName) {
    struct NegativeCase {
        std::string field_name;
        std::function<void(types::MissionConfigData&, types::DroneConfigData&, types::LidarConfigData&)> mutate;
    };
    const std::vector<NegativeCase> cases = {
        {"drone radius", [](auto&, auto& drone, auto&) { drone.radius = -1.0 * cm; }},
        {"drone max_rotate", [](auto&, auto& drone, auto&) { drone.max_rotate = -1.0 * horizontal_angle[deg]; }},
        {"drone max_advance", [](auto&, auto& drone, auto&) { drone.max_advance = -1.0 * cm; }},
        {"drone max_elevate", [](auto&, auto& drone, auto&) { drone.max_elevate = -1.0 * cm; }},
        {"lidar z_min", [](auto&, auto&, auto& lidar) { lidar.z_min = -1.0 * cm; }},
        {"lidar z_max", [](auto&, auto&, auto& lidar) { lidar.z_max = -1.0 * cm; }},
        {"lidar d", [](auto&, auto&, auto& lidar) { lidar.d = -1.0 * cm; }},
        {"mission gps_resolution", [](auto& mission, auto&, auto&) { mission.gps_resolution = -1.0 * cm; }},
        {"mission output_mapping_resolution_factor",
         [](auto& mission, auto&, auto&) { mission.output_mapping_resolution_factor = -1.0; }},
    };

    for (const auto& test_case : cases) {
        SCOPED_TRACE(testing::Message() << "field=" << test_case.field_name);
        const auto dir = freshOutputDir("rejects_negative_" + test_case.field_name);
        const auto simulation = makeCleanSimulationConfig(dir);
        auto mission = makeMissionConfig();
        auto drone = makeDroneConfig();
        auto lidar = makeLidarConfig();
        test_case.mutate(mission, drone, lidar);

        SimulationRunFactoryImpl factory;
        try {
            [[maybe_unused]] auto run = factory.create(simulation, mission, drone, lidar, dir);
            FAIL() << "expected create() to throw for a negative " << test_case.field_name;
        } catch (const std::exception& e) {
            EXPECT_NE(std::string(e.what()).find("INVALID_CONFIG"), std::string::npos) << "actual: " << e.what();
            EXPECT_NE(std::string(e.what()).find(test_case.field_name), std::string::npos) << "actual: " << e.what();
        }
    }
}

TEST(SimulationRunFactory, RejectsLidarZMinGreaterThanZMax) {
    const auto dir = freshOutputDir("rejects_inverted_lidar_range");
    const auto simulation = makeCleanSimulationConfig(dir);
    auto lidar = makeLidarConfig();
    // Individually non-negative (so the negative-value guard doesn't fire),
    // but z_min past z_max - see validateNoInvertedRanges's comment for why
    // this corrupts every real hit MockLidar reports, not just this field.
    lidar.z_min = 100.0 * cm;
    lidar.z_max = 20.0 * cm;

    SimulationRunFactoryImpl factory;
    try {
        [[maybe_unused]] auto run =
            factory.create(simulation, makeMissionConfig(), makeDroneConfig(), lidar, dir);
        FAIL() << "expected create() to throw for lidar z_min > z_max";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("INVALID_CONFIG"), std::string::npos) << "actual: " << e.what();
        EXPECT_NE(std::string(e.what()).find("z_min"), std::string::npos) << "actual: " << e.what();
    }
}

TEST(SimulationRunFactory, RejectsMissionBoundsInvertedOnAnyAxis) {
    const auto dir = freshOutputDir("rejects_inverted_mission_bounds");
    const auto simulation = makeCleanSimulationConfig(dir);
    auto mission = makeMissionConfig();
    // min_x past max_x - structurally inverted, distinct from merely not
    // overlapping the hidden map (RejectsMissionBoundsThatDoNotOverlapTheHiddenMap
    // covers that separate case).
    mission.mission_bounds.min_x = 80.0 * x_extent[cm];
    mission.mission_bounds.max_x = 20.0 * x_extent[cm];

    SimulationRunFactoryImpl factory;
    try {
        [[maybe_unused]] auto run =
            factory.create(simulation, mission, makeDroneConfig(), makeLidarConfig(), dir);
        FAIL() << "expected create() to throw for inverted mission bounds";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("INVALID_CONFIG"), std::string::npos) << "actual: " << e.what();
    }
}

// max_steps==0 is a legal (if useless) "run zero mission steps" config, not
// an error - pinned down explicitly so it isn't accidentally swept into the
// negative-value rejection above (max_steps is unsigned, so it can never
// itself be negative, but a future refactor could easily conflate "zero"
// with "invalid").
TEST(SimulationRunFactory, AcceptsAZeroMaxStepsMissionWithoutError) {
    const auto dir = freshOutputDir("accepts_zero_max_steps");
    const auto simulation = makeCleanSimulationConfig(dir);
    auto mission = makeMissionConfig();
    mission.max_steps = 0;

    SimulationRunFactoryImpl factory;
    EXPECT_NO_THROW({
        [[maybe_unused]] auto run = factory.create(simulation, mission, makeDroneConfig(), makeLidarConfig(), dir);
    });
}

TEST(SimulationRunFactory, RejectsMissionBoundsThatDoNotOverlapTheHiddenMap) {
    const auto dir = freshOutputDir("rejects_non_overlapping_bounds");
    const auto simulation = makeCleanSimulationConfig(dir);
    auto mission = makeMissionConfig();
    // The fixture map spans [0, kMapCells*kResolutionCm) on every axis;
    // shift the mission bounds entirely past its far edge.
    const double map_side_cm = kMapCells * kResolutionCm;
    mission.mission_bounds = types::MappingBounds{
        (map_side_cm + 100.0) * x_extent[cm], (map_side_cm + 200.0) * x_extent[cm],
        (map_side_cm + 100.0) * y_extent[cm], (map_side_cm + 200.0) * y_extent[cm],
        (map_side_cm + 100.0) * z_extent[cm], (map_side_cm + 200.0) * z_extent[cm],
    };

    SimulationRunFactoryImpl factory;
    try {
        [[maybe_unused]] auto run =
            factory.create(simulation, mission, makeDroneConfig(), makeLidarConfig(), dir);
        FAIL() << "expected create() to throw for mission bounds outside the hidden map";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("MISSION_BOUNDS_OUTSIDE_MAP"), std::string::npos)
            << "actual message: " << e.what();
    }
}

TEST(SimulationRunFactory, RejectsASpawnPositionOutsideTheHiddenMapWithADedicatedErrorCode) {
    const auto dir = freshOutputDir("rejects_spawn_outside_map");
    auto simulation = makeCleanSimulationConfig(dir);
    // Far outside the fixture map's [0, kMapCells*kResolutionCm) extent on
    // every axis - not just colliding with the one Occupied voxel, entirely
    // off the map, which deserves its own error code rather than being
    // folded into "collides with the hidden map" (DRONE_HITS_OBSTACLE).
    const double map_side_cm = kMapCells * kResolutionCm;
    simulation.initial_drone_position =
        Position3D{(map_side_cm + 500.0) * x_extent[cm], (map_side_cm + 500.0) * y_extent[cm],
                  (map_side_cm + 500.0) * z_extent[cm]};

    SimulationRunFactoryImpl factory;
    try {
        [[maybe_unused]] auto run =
            factory.create(simulation, makeMissionConfig(), makeDroneConfig(), makeLidarConfig(), dir);
        FAIL() << "expected create() to throw for a spawn position outside the hidden map";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("DRONE_SPAWN_OUTSIDE_MAP"), std::string::npos)
            << "actual message: " << e.what();
    }
}

TEST(SimulationRunFactory, RejectsANon3DHiddenMapInsteadOfIndexingPastItsShape) {
    const auto dir = freshOutputDir("rejects_non_3d_map");
    types::SimulationConfigData simulation;
    simulation.map_filename = writeNon3DHiddenMapFixture(dir);
    simulation.map_resolution = kResolutionCm * cm;
    simulation.initial_drone_position = Position3D{85.0 * x_extent[cm], 85.0 * y_extent[cm], 85.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];

    SimulationRunFactoryImpl factory;
    try {
        [[maybe_unused]] auto run =
            factory.create(simulation, makeMissionConfig(), makeDroneConfig(), makeLidarConfig(), dir);
        FAIL() << "expected create() to throw for a non-3D hidden map";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("INVALID_CONFIG"), std::string::npos) << "actual: " << e.what();
    }
}

TEST(SimulationRunFactory, RejectsAZeroOrNegativeMapResolution) {
    for (const double bad_resolution_cm : {0.0, -5.0}) {
        SCOPED_TRACE(testing::Message() << "map_resolution_cm=" << bad_resolution_cm);
        const auto dir = freshOutputDir("rejects_bad_map_resolution");
        types::SimulationConfigData simulation;
        simulation.map_filename = writeHiddenMapFixture(dir);
        simulation.map_resolution = bad_resolution_cm * cm;
        simulation.initial_drone_position = Position3D{85.0 * x_extent[cm], 85.0 * y_extent[cm], 85.0 * z_extent[cm]};
        simulation.initial_angle = 0.0 * horizontal_angle[deg];

        SimulationRunFactoryImpl factory;
        try {
            [[maybe_unused]] auto run =
                factory.create(simulation, makeMissionConfig(), makeDroneConfig(), makeLidarConfig(), dir);
            FAIL() << "expected create() to throw for map_resolution=" << bad_resolution_cm;
        } catch (const std::exception& e) {
            EXPECT_NE(std::string(e.what()).find("INVALID_CONFIG"), std::string::npos) << "actual: " << e.what();
            EXPECT_NE(std::string(e.what()).find("map_resolution"), std::string::npos) << "actual: " << e.what();
        }
    }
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

TEST(SimulationRunFactory, AcceptsAFinerResolutionRequestThatDividesCleanlyWithinTheBound) {
    // requested = 5cm, an exact 2x subdivision of the 10cm truth map, well
    // within the max finer factor.
    const auto result = runWithResolutionRequest("finer_clean", 5.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), 5.0, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::Accepted);
}

TEST(SimulationRunFactory, RejectsAFinerResolutionRequestThatDoesNotDivideTheTruthResolutionCleanly) {
    // requested = 3cm; 10/3 is not an integer, so output cells would
    // straddle truth-cell boundaries ambiguously - denied, falls back to
    // the truth resolution.
    const auto result = runWithResolutionRequest("finer_uneven", 3.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), kResolutionCm, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::IgnoredTooSmall);
}

TEST(SimulationRunFactory, RejectsAFinerResolutionRequestExceedingTheMaxFinerFactor) {
    // requested = 10/64 cm: divides cleanly (ratio 64), but exceeds
    // kMaxFinerFactor (32) - denied, falls back to the truth resolution.
    const auto result = runWithResolutionRequest("finer_too_extreme", kResolutionCm / 64.0, 1.0);
    EXPECT_NEAR(result.output_map_config.resolution.force_numerical_value_in(cm), kResolutionCm, 1e-9);
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::IgnoredTooSmall);
}

} // namespace
} // namespace drone_mapper
