#include <drone_mapper/SimpleFrontierMappingAlgorithmImpl.h>

#include <tests/support/SyntheticMap.h>

#include <mp-units/systems/si/math.h>

#include <gtest/gtest.h>

// Component test for SimpleFrontierMappingAlgorithmImpl, black-box via the
// single frozen IMappingAlgorithm::nextStep entry point - same testing style
// as MappingAlgorithmTest.cpp/GreedyMappingAlgorithmTest.cpp. Unlike those
// files, runUntilTerminal below actually applies each emitted movement
// command to a local DroneState between calls (mirroring MockMovement's own
// rotate/advance/elevate math) rather than replaying a single fixed state
// forever - needed because this class's mop-up fallback (see
// findMoppedUpCandidate) can require genuine multi-step movement even in
// scenarios where earlier revisions of this file never actually moved.
// Nothing here simulates real *scanning* writing back to the map (that's
// DroneControl's/the integration tests' job), so the belief map is exactly
// what each test explicitly sets it to for the whole run - only position/
// heading advance to reflect the algorithm's own movement commands.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 100.0;
constexpr std::size_t kGridSide = 11; // odd, so a center cell exists.
constexpr std::size_t kCenterIndex = kGridSide / 2;

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{20.0 * cm, 120.0 * cm, 2.5 * cm, 5};
}

types::DroneConfigData makeDroneConfig() {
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

Position3D cellWorldPosition(std::size_t ix, std::size_t iy, std::size_t iz) {
    return Position3D{(static_cast<double>(ix) + 0.5) * kResolutionCm * x_extent[cm],
                      (static_cast<double>(iy) + 0.5) * kResolutionCm * y_extent[cm],
                      (static_cast<double>(iz) + 0.5) * kResolutionCm * z_extent[cm]};
}

Position3D centerWorldPosition() {
    return cellWorldPosition(kCenterIndex, kCenterIndex, kCenterIndex);
}

types::DroneState centerState() {
    return types::DroneState{
        centerWorldPosition(), Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, 0};
}

// Applies a movement command to `state` using the same destination formula
// MockMovement itself uses (see src/MockMovement.cpp) - this test drives the
// algorithm alone, with no real DroneControlImpl/MockMovement in the loop,
// so something has to advance position/heading between calls or a command
// requiring genuine progress (e.g. the mop-up fallback's route) would look
// identical on every subsequent call and the algorithm would never observe
// itself arriving anywhere.
types::DroneState applyMovement(types::DroneState state, const types::MovementCommand& command) {
    switch (command.type) {
    case types::MovementCommandType::Rotate: {
        const HorizontalAngle signed_angle =
            (command.rotation == types::RotationDirection::Left) ? command.angle : -command.angle;
        state.heading = Orientation{state.heading.horizontal + signed_angle, state.heading.altitude};
        break;
    }
    case types::MovementCommandType::Advance: {
        const double dist_cm = command.distance.force_numerical_value_in(cm);
        const double cos_h = si::cos(state.heading.horizontal).force_numerical_value_in(mp::one);
        const double sin_h = si::sin(state.heading.horizontal).force_numerical_value_in(mp::one);
        state.position = Position3D{
            state.position.x + dist_cm * cos_h * x_extent[cm],
            state.position.y + dist_cm * sin_h * y_extent[cm],
            state.position.z,
        };
        break;
    }
    case types::MovementCommandType::Elevate:
        state.position = Position3D{
            state.position.x, state.position.y,
            state.position.z + command.distance.force_numerical_value_in(cm) * z_extent[cm],
        };
        break;
    case types::MovementCommandType::Hover:
        break;
    }
    return state;
}

// Drives nextStep until a terminal status is returned or `max_calls` is
// exceeded (proving the loop actually terminates), applying every emitted
// movement command to `state` along the way (see applyMovement). Returns
// the terminal command, and fails if any emitted movement command exceeds
// the drone's configured limits.
types::MappingStepCommand runUntilTerminal(SimpleFrontierMappingAlgorithmImpl& algo, types::DroneState state,
                                           const types::DroneConfigData& drone, std::size_t max_calls) {
    for (std::size_t i = 0; i < max_calls; ++i) {
        const auto command = algo.nextStep(state, nullptr);
        if (command.movement.has_value()) {
            const auto& mov = *command.movement;
            switch (mov.type) {
            case types::MovementCommandType::Rotate:
                EXPECT_LE(mov.angle.force_numerical_value_in(deg), drone.max_rotate.force_numerical_value_in(deg) + 1e-6);
                break;
            case types::MovementCommandType::Advance:
                EXPECT_LE(std::abs(mov.distance.force_numerical_value_in(cm)),
                         drone.max_advance.force_numerical_value_in(cm) + 1e-6);
                break;
            case types::MovementCommandType::Elevate:
                EXPECT_LE(std::abs(mov.distance.force_numerical_value_in(cm)),
                         drone.max_elevate.force_numerical_value_in(cm) + 1e-6);
                break;
            case types::MovementCommandType::Hover:
                break;
            }
            state = applyMovement(state, mov);
        }
        if (command.status != types::AlgorithmStatus::Working) {
            EXPECT_FALSE(command.movement.has_value());
            EXPECT_FALSE(command.scan_orientation.has_value());
            return command;
        }
    }
    ADD_FAILURE() << "nextStep did not reach a terminal status within " << max_calls << " calls";
    return {};
}

TEST(SimpleFrontierMappingAlgorithm, FullyKnownBoxedInDroneFinishesCleanly) {
    // Every cell Occupied except the drone's own starting cell: the drone is
    // provably boxed in and the entire map is already fully known, so the
    // mission must terminate as plain Finished.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    const auto drone = makeDroneConfig();
    SimpleFrontierMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone,
                                            *map);
    const auto terminal = runUntilTerminal(algo, centerState(), drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::Finished);
}

TEST(SimpleFrontierMappingAlgorithm, UnreachablePocketOfUnmappedVoxelsYieldsFinishedWithUnmappableVoxels) {
    // Same fully-boxed-in setup, but with one Unmapped voxel in the far
    // corner - unreachable, since every neighbor around the drone's own cell
    // is Occupied, so the safe graph never extends anywhere at all.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);
    map->set(cellWorldPosition(kGridSide - 1, kGridSide - 1, kGridSide - 1), types::VoxelOccupancy::Unmapped);

    const auto drone = makeDroneConfig();
    SimpleFrontierMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone,
                                            *map);
    const auto terminal = runUntilTerminal(algo, centerState(), drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

TEST(SimpleFrontierMappingAlgorithm, FirstStepFromAnUnexploredMapIsAlwaysAScanNeverAMove) {
    // Bootstrap case: the immediate neighborhood is entirely Unmapped, so
    // there is nothing safe to route through yet - the very first call must
    // sweep in place rather than guess a movement into unproven territory.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Unmapped);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    SimpleFrontierMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(),
                                            makeDroneConfig(), *map);
    const auto command = algo.nextStep(centerState(), nullptr);

    EXPECT_EQ(command.status, types::AlgorithmStatus::Working);
    EXPECT_FALSE(command.movement.has_value());
    ASSERT_TRUE(command.scan_orientation.has_value());
}

TEST(SimpleFrontierMappingAlgorithm, MopsUpAnIsolatedVoxelBelowEligibilityBeforeConcludingUnmappable) {
    // The whole grid is already fully Empty (explored) except for exactly
    // one lone Unmapped voxel a few cells away from the drone - reachable
    // (there's a clear safe path to its vicinity) but nowhere near
    // kMinUnmappedForVantage worth of unexplored territory, so it's never an
    // *eligible* candidate (see findFrontierPath/pickNearestCandidate).
    // findMoppedUpCandidate's relaxed fallback still makes the drone visit
    // and sweep the safe cells bordering it as a last resort, once nothing
    // eligible remains - but since this is a pure algorithm-only test (no
    // real MockLidar/ScanResultToVoxels updating the belief map), sweeping
    // never actually resolves the voxel itself, so once every bordering safe
    // cell has been tried, the mission still correctly concludes
    // FinishedWithUnmappableVoxels - just after genuinely attempting it,
    // not by ignoring it outright the way the eligibility bar alone would.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Empty);
    map->set(cellWorldPosition(kCenterIndex + 3, kCenterIndex, kCenterIndex), types::VoxelOccupancy::Unmapped);

    const auto drone = makeDroneConfig();
    SimpleFrontierMappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone,
                                            *map);
    const auto terminal = runUntilTerminal(algo, centerState(), drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

} // namespace
} // namespace drone_mapper
