#include <drone_mapper/GreedyMappingAlgorithmImpl.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

// Component test for GreedyMappingAlgorithmImpl, black-box via the single
// frozen IMappingAlgorithm::nextStep entry point - same testing style as
// MappingAlgorithmTest.cpp. Hand-built synthetic output maps pin down what
// nextStep must do; nothing here simulates real scanning/movement (that is
// DroneControl's and the integration tests' job), and - like
// MappingAlgorithmTest.cpp - the DroneState passed in stays fixed across
// calls in the "boxed in" tests: the algorithm's own internal accounting
// (rotated_steps_since_stop_) is what drives its systematic-search-then-
// fallback behavior, not the test harness simulating real movement.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 100.0;
constexpr std::size_t kGridSide = 11; // odd, so a center cell exists.
constexpr std::size_t kCenterIndex = kGridSide / 2;

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{20.0 * cm, 120.0 * cm, 2.5 * cm, 5};
}

types::DroneConfigData makeDroneConfig() {
    // Tiny radius keeps the safety-check neighborhood local to each cell's
    // immediate ring, same reasoning as MappingAlgorithmTest.cpp's fixtures.
    return types::DroneConfigData{1.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

types::MissionConfigData makeMissionConfig(double side_cm) {
    types::MissionConfigData mission;
    mission.max_steps = 10000;
    mission.gps_resolution = kResolutionCm * cm;
    mission.output_mapping_resolution_factor = 1.0;
    mission.mission_bounds = types::MappingBounds{
        0.0 * x_extent[cm], side_cm * x_extent[cm],
        0.0 * y_extent[cm], side_cm * y_extent[cm],
        0.0 * z_extent[cm], side_cm * z_extent[cm],
    };
    return mission;
}

Position3D centerWorldPosition() {
    const double c = (static_cast<double>(kCenterIndex) + 0.5) * kResolutionCm;
    return Position3D{c * x_extent[cm], c * y_extent[cm], c * z_extent[cm]};
}

types::DroneState centerState() {
    return types::DroneState{
        centerWorldPosition(), Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, 0};
}

// Drives nextStep until a terminal status is returned or `max_calls` is
// exceeded (proving the loop actually terminates - the "never hangs"
// property). Returns the terminal command.
types::MappingStepCommand runUntilTerminal(GreedyMappingAlgorithmImpl& algo, const types::DroneState& state,
                                           std::size_t max_calls) {
    for (std::size_t i = 0; i < max_calls; ++i) {
        const auto command = algo.nextStep(state, nullptr);
        if (command.status != types::AlgorithmStatus::Working) {
            EXPECT_FALSE(command.movement.has_value());
            EXPECT_FALSE(command.scan_orientation.has_value());
            return command;
        }
    }
    ADD_FAILURE() << "nextStep did not reach a terminal status within " << max_calls << " calls";
    return {};
}

TEST(GreedyMappingAlgorithm, FullyKnownBoxedInDroneFinishesCleanly) {
    // Every cell Occupied except the drone's own starting cell: the drone is
    // provably boxed in and the entire map is already fully known, so the
    // mission must terminate as plain Finished.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    GreedyMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(),
                                    makeDroneConfig(), *map);
    const auto terminal = runUntilTerminal(algo, centerState(), 100000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::Finished);
}

TEST(GreedyMappingAlgorithm, UnreachablePocketOfUnmappedVoxelsYieldsFinishedWithUnmappableVoxels) {
    // Same fully-boxed-in setup, but with one Unmapped voxel in the far
    // corner - far enough from the drone's cell (and every neighbor's own
    // local safety-check neighborhood) that it can never become a reachable
    // BFS frontier candidate.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);
    const double corner = (static_cast<double>(kGridSide) - 0.5) * kResolutionCm;
    map->set(Position3D{corner * x_extent[cm], corner * y_extent[cm], corner * z_extent[cm]},
             types::VoxelOccupancy::Unmapped);

    GreedyMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(),
                                    makeDroneConfig(), *map);
    const auto terminal = runUntilTerminal(algo, centerState(), 100000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

TEST(GreedyMappingAlgorithm, FirstStepFromAnUnexploredMapIsAlwaysAScanNeverAMove) {
    // Bootstrap case: the immediate neighborhood is entirely Unmapped, so
    // the very first advance attempt must be blocked-by-Unmapped, which
    // means the algorithm must scan rather than guess a movement into
    // unproven territory.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Unmapped);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    GreedyMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(),
                                    makeDroneConfig(), *map);
    const auto command = algo.nextStep(centerState(), nullptr);

    EXPECT_EQ(command.status, types::AlgorithmStatus::Working);
    EXPECT_FALSE(command.movement.has_value());
    ASSERT_TRUE(command.scan_orientation.has_value());
}

TEST(GreedyMappingAlgorithm, OpenCorridorAdvancesInLargestSafeChunkNotSmallSteps) {
    // A large, fully-Empty volume with plenty of clearance in every
    // direction: the very first step must be a single Advance command using
    // (close to) the full max_advance chunk - never a small/arbitrary
    // increment (requirement: "use steps as large as possible").
    constexpr double kFineResolutionCm = 10.0;
    constexpr std::size_t kSide = 60;
    auto map = test_support::makeSyntheticMap(kSide, kSide, kSide, kFineResolutionCm * cm,
                                              types::VoxelOccupancy::Empty);

    types::MissionConfigData mission = makeMissionConfig(kSide * kFineResolutionCm);
    mission.gps_resolution = kFineResolutionCm * cm;
    const types::DroneConfigData drone = makeDroneConfig(); // max_advance = 50cm

    const Position3D start{
        (kSide * kFineResolutionCm / 2.0) * x_extent[cm],
        (kSide * kFineResolutionCm / 2.0) * y_extent[cm],
        (kSide * kFineResolutionCm / 2.0) * z_extent[cm],
    };
    const types::DroneState state{
        start, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, 0};

    GreedyMappingAlgorithmImpl algo(mission, makeLidarConfig(), drone, *map);
    const auto command = algo.nextStep(state, nullptr);

    EXPECT_EQ(command.status, types::AlgorithmStatus::Working);
    ASSERT_TRUE(command.movement.has_value());
    EXPECT_EQ(command.movement->type, types::MovementCommandType::Advance);
    EXPECT_NEAR(command.movement->distance.force_numerical_value_in(cm),
               drone.max_advance.force_numerical_value_in(cm), 1e-6);
}

TEST(GreedyMappingAlgorithm, NeverExceedsConfiguredMovementLimits) {
    // Drive the algorithm through a mixed-obstacle scenario and confirm
    // every single emitted command stays within max_rotate/max_advance/
    // max_elevate, regardless of which branch (advance/rotate/fallback
    // pursuit) produced it.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Unmapped);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);
    // A nearby obstacle so the drone is forced through rotate/scan/advance
    // branches rather than always cleanly advancing.
    map->set(Position3D{
                 (static_cast<double>(kCenterIndex) + 1.5) * kResolutionCm * x_extent[cm],
                 (static_cast<double>(kCenterIndex) + 0.5) * kResolutionCm * y_extent[cm],
                 (static_cast<double>(kCenterIndex) + 0.5) * kResolutionCm * z_extent[cm],
             },
             types::VoxelOccupancy::Occupied);

    const auto drone = makeDroneConfig();
    GreedyMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone, *map);

    types::DroneState state = centerState();
    for (int i = 0; i < 500; ++i) {
        const auto command = algo.nextStep(state, nullptr);
        if (command.status != types::AlgorithmStatus::Working) {
            break;
        }
        if (command.movement.has_value()) {
            const auto& mov = *command.movement;
            switch (mov.type) {
            case types::MovementCommandType::Rotate:
                EXPECT_LE(mov.angle.force_numerical_value_in(deg),
                         drone.max_rotate.force_numerical_value_in(deg) + 1e-6);
                break;
            case types::MovementCommandType::Advance:
                EXPECT_LE(std::abs(mov.distance.force_numerical_value_in(cm)),
                         drone.max_advance.force_numerical_value_in(cm) + 1e-6);
                EXPECT_GT(std::abs(mov.distance.force_numerical_value_in(cm)), 0.0);
                break;
            case types::MovementCommandType::Elevate:
                EXPECT_LE(std::abs(mov.distance.force_numerical_value_in(cm)),
                         drone.max_elevate.force_numerical_value_in(cm) + 1e-6);
                EXPECT_GT(std::abs(mov.distance.force_numerical_value_in(cm)), 0.0);
                break;
            case types::MovementCommandType::Hover:
                break;
            }
        }
    }
}

} // namespace
} // namespace drone_mapper
