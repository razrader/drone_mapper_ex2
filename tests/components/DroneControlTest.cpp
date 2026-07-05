#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>

#include <tests/support/FakeMappingAlgorithm.h>
#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

// Component test for DroneControlImpl. Per the spec, this component test
// also exercises MockGPS/MockMovement (their own concrete implementations,
// not mocked away) - only the mapping algorithm is scripted, via
// FakeMappingAlgorithm, so each test controls exactly what command
// DroneControlImpl has to react to.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kMapCells = 40;

types::DroneConfigData makeDroneConfig() {
    return types::DroneConfigData{15.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

types::MissionConfigData makeMissionConfig() {
    types::MissionConfigData mission;
    mission.max_steps = 1000;
    mission.gps_resolution = kResolutionCm * cm;
    mission.output_mapping_resolution_factor = 1.0;
    return mission;
}

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{20.0 * cm, 120.0 * cm, 2.5 * cm, 1};
}

Orientation east() {
    return Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]};
}

Position3D droneStart() {
    return Position3D{200.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]};
}

types::MappingStepCommand workingCommand(std::optional<types::MovementCommand> movement,
                                         std::optional<Orientation> scan_orientation = std::nullopt) {
    return types::MappingStepCommand{movement, scan_orientation, types::AlgorithmStatus::Working};
}

types::MappingStepCommand terminalCommand(types::AlgorithmStatus status) {
    return types::MappingStepCommand{std::nullopt, std::nullopt, status};
}

// Bundles every collaborator DroneControlImpl needs, all built on the same
// small synthetic hidden map, so each test just supplies the scripted
// algorithm command(s).
struct Fixture {
    std::unique_ptr<Map3DImpl> hidden_map = test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells,
                                                                           kResolutionCm * cm);
    std::unique_ptr<Map3DImpl> output_map = test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells,
                                                                           kResolutionCm * cm,
                                                                           types::VoxelOccupancy::Unmapped);
    MockGPS gps{droneStart(), east(), kResolutionCm * cm};
    types::DroneConfigData drone_config = makeDroneConfig();
    MockMovement movement{gps, *hidden_map, drone_config};
    MockLidar lidar{makeLidarConfig(), *hidden_map, gps};

    std::unique_ptr<test_support::FakeMappingAlgorithm> algorithm;
    std::unique_ptr<DroneControlImpl> control;

    explicit Fixture(std::vector<types::MappingStepCommand> scripted_commands) {
        algorithm = std::make_unique<test_support::FakeMappingAlgorithm>(
            makeMissionConfig(), makeLidarConfig(), drone_config, *output_map, std::move(scripted_commands));
        control = std::make_unique<DroneControlImpl>(
            drone_config, makeMissionConfig(), lidar, gps, movement, *output_map, *algorithm);
    }
};

TEST(DroneControl, AdvanceWithinLimitSucceedsAndMovesDrone) {
    Fixture fixture({workingCommand(types::MovementCommand{
        types::MovementCommandType::Advance, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 30.0 * cm})});

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Continue);
    // Heading east: advancing 30cm should move +x by 30cm (within f.p. tolerance).
    EXPECT_NEAR(fixture.gps.position().x.force_numerical_value_in(cm),
                droneStart().x.force_numerical_value_in(cm) + 30.0, 1e-6);
}

TEST(DroneControl, AdvanceExceedingLimitReturnsErrorAndDoesNotMove) {
    // max_advance is 50cm; ask for 999cm.
    Fixture fixture({workingCommand(types::MovementCommand{
        types::MovementCommandType::Advance, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 999.0 * cm})});

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Error);
    EXPECT_NE(result.message.find("exceeds max"), std::string::npos);
    EXPECT_EQ(fixture.gps.position().x, droneStart().x) << "an illegal command must never reach MockMovement";
}

TEST(DroneControl, RotateExceedingLimitReturnsError) {
    // max_rotate is 45deg; ask for 180deg.
    Fixture fixture({workingCommand(types::MovementCommand{
        types::MovementCommandType::Rotate, types::RotationDirection::Left, 180.0 * horizontal_angle[deg], 0.0 * cm})});

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Error);
    EXPECT_EQ(fixture.gps.heading().horizontal, east().horizontal);
}

TEST(DroneControl, ElevateExceedingLimitReturnsError) {
    // max_elevate is 40cm; ask for 500cm.
    Fixture fixture({workingCommand(types::MovementCommand{
        types::MovementCommandType::Elevate, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 500.0 * cm})});

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Error);
    EXPECT_EQ(fixture.gps.position().z, droneStart().z);
}

TEST(DroneControl, CollisionDuringLegalMovementIsRecoverableNotFatal) {
    // 30cm is within max_advance, but a wall sits 10cm ahead in the hidden map -
    // MockMovement's own collision check must fail this, independent of the
    // (passing) limit check DroneControlImpl already did. A rejected
    // movement is treated as a recoverable no-op (same as Hover), not
    // mission-fatal: belief (the algorithm's own safety check) and reality
    // (MockMovement, checking the true hidden map) can structurally
    // disagree whenever the output map's resolution differs from the truth
    // map's, so an occasional real rejection is expected, not exceptional -
    // see algorithm.md's "self-adjacent hazard" investigation.
    Fixture fixture({workingCommand(types::MovementCommand{
        types::MovementCommandType::Advance, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 30.0 * cm})});
    fixture.hidden_map->set(Position3D{215.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]},
                            types::VoxelOccupancy::Occupied);

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Continue);
    EXPECT_EQ(fixture.gps.position().x, droneStart().x);
}

TEST(DroneControl, HoverCommandContinuesWithoutMovingOrScanning) {
    Fixture fixture({workingCommand(types::MovementCommand{})}); // default type = Hover

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Continue);
    EXPECT_EQ(fixture.gps.position().x, droneStart().x);
}

TEST(DroneControl, ScanCommandAppliesHitToOutputMap) {
    Fixture fixture({workingCommand(std::nullopt, east())});
    // Obstacle 50cm straight ahead (east) of the drone in the hidden map.
    fixture.hidden_map->set(Position3D{250.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]},
                            types::VoxelOccupancy::Occupied);

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Continue);
    const auto voxel = fixture.output_map->atVoxel(
        Position3D{250.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]});
    EXPECT_EQ(voxel, types::VoxelOccupancy::Occupied);
    // The path leading up to the hit must be marked Empty, not left Unmapped.
    const auto near_voxel = fixture.output_map->atVoxel(
        Position3D{205.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]});
    EXPECT_EQ(near_voxel, types::VoxelOccupancy::Empty);
}

TEST(DroneControl, FinishedStatusReturnsCompletedWithoutValidatingMovement) {
    // Deliberately attach an over-limit movement to a Finished status: it
    // must never be validated/executed - Finished/FinishedWithUnmappableVoxels
    // short-circuit unconditionally.
    auto command = terminalCommand(types::AlgorithmStatus::Finished);
    command.movement = types::MovementCommand{
        types::MovementCommandType::Advance, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 9999.0 * cm};
    Fixture fixture({command});

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Completed);
    EXPECT_EQ(fixture.gps.position().x, droneStart().x);
}

TEST(DroneControl, FinishedWithUnmappableVoxelsReturnsCompleted) {
    Fixture fixture({terminalCommand(types::AlgorithmStatus::FinishedWithUnmappableVoxels)});

    const auto result = fixture.control->step();
    EXPECT_EQ(result.status, types::DroneStepStatus::Completed);
}

TEST(DroneControl, StepIndexAdvancesOnlyOnContinueNotOnError) {
    Fixture fixture({
        workingCommand(types::MovementCommand{
            types::MovementCommandType::Advance, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 10.0 * cm}),
        workingCommand(types::MovementCommand{
            types::MovementCommandType::Advance, types::RotationDirection::Left, 0.0 * horizontal_angle[deg], 9999.0 * cm}),
    });

    EXPECT_EQ(fixture.control->state().step_index, 0u);
    ASSERT_EQ(fixture.control->step().status, types::DroneStepStatus::Continue);
    EXPECT_EQ(fixture.control->state().step_index, 1u);
    ASSERT_EQ(fixture.control->step().status, types::DroneStepStatus::Error);
    EXPECT_EQ(fixture.control->state().step_index, 1u) << "a rejected command must not advance the step counter";
}

} // namespace
} // namespace drone_mapper
