#include <drone_mapper/MappingAlgorithmImpl.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <set>
#include <utility>

// Component test for MappingAlgorithmImpl, black-box via the single frozen
// IMappingAlgorithm::nextStep entry point (see PLAN.md for the algorithm's
// internal design). We don't reach into private BFS/safety internals -
// instead we hand-build small synthetic output maps whose occupancy pattern
// pins down what nextStep must do, and drive the state machine by hand
// (nothing here simulates real scanning/movement - that's DroneControl's
// and the integration tests' job).

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 100.0;
constexpr std::size_t kGridSide = 11; // odd, so a center cell exists.
constexpr std::size_t kCenterIndex = kGridSide / 2;

types::LidarConfigData makeLidarConfig() {
    return types::LidarConfigData{20.0 * cm, 120.0 * cm, 2.5 * cm, 5};
}

types::DroneConfigData makeDroneConfig() {
    // Tiny radius keeps the safety-check neighborhood (check_r-derived) local
    // to each cell's immediate ring, so a stray Unmapped voxel placed far
    // enough away is guaranteed not to influence any candidacy check.
    return types::DroneConfigData{1.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

types::MissionConfigData makeMissionConfig() {
    types::MissionConfigData mission;
    mission.max_steps = 10000;
    mission.gps_resolution = kResolutionCm * cm;
    mission.output_mapping_resolution_factor = 1.0;
    mission.mission_bounds = types::MappingBounds{
        0.0 * x_extent[cm], kGridSide * kResolutionCm * x_extent[cm],
        0.0 * y_extent[cm], kGridSide * kResolutionCm * y_extent[cm],
        0.0 * z_extent[cm], kGridSide * kResolutionCm * z_extent[cm],
    };
    return mission;
}

Position3D centerWorldPosition() {
    const double c = (static_cast<double>(kCenterIndex) + 0.5) * kResolutionCm;
    return Position3D{c * x_extent[cm], c * y_extent[cm], c * z_extent[cm]};
}

types::DroneState centerState() {
    return types::DroneState{centerWorldPosition(), Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, 0};
}

// Drives nextStep until a terminal status is returned or `max_calls` is
// exceeded (a hard bound proving the loop actually terminates - this is the
// "never hangs" property from the two fatal invariants). Every non-terminal
// response along the way must be a pure scan-in-place step (this whole
// scenario boxes the drone in on all sides, so no movement should ever be
// proposed). Returns the terminal command.
types::MappingStepCommand runUntilTerminal(MappingAlgorithmImpl& algo, const types::DroneState& state,
                                           std::size_t max_calls,
                                           std::set<std::pair<double, double>>& seen_scan_cones) {
    for (std::size_t i = 0; i < max_calls; ++i) {
        const auto command = algo.nextStep(state, nullptr);
        if (command.status != types::AlgorithmStatus::Working) {
            EXPECT_FALSE(command.movement.has_value());
            EXPECT_FALSE(command.scan_orientation.has_value());
            return command;
        }
        EXPECT_FALSE(command.movement.has_value()) << "boxed-in drone must never be issued a movement command";
        if (!command.scan_orientation.has_value()) {
            ADD_FAILURE() << "expected a scan orientation on a Working step but got none";
            return command;
        }
        // Same (horizontal, altitude) pair repeating would mean a cone was
        // re-fired within one sweep - the same horizontal angle legitimately
        // recurs across buildScanDirections()'s different altitude bands, so
        // the pair (not horizontal alone) is the real uniqueness key.
        const double h = command.scan_orientation->horizontal.force_numerical_value_in(deg);
        const double a = command.scan_orientation->altitude.force_numerical_value_in(deg);
        EXPECT_TRUE(seen_scan_cones.insert({h, a}).second)
            << "same scan cone reused twice within what should be a single sweep";
    }
    ADD_FAILURE() << "nextStep did not reach a terminal status within " << max_calls << " calls";
    return {};
}

TEST(MappingAlgorithm, FullyKnownBoxedInDroneFinishesCleanly) {
    // Every cell Occupied except the drone's own starting cell: the drone is
    // provably boxed in and the entire map is already fully known, so the
    // mission must terminate as plain Finished (no Unmapped voxels anywhere).
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    MappingAlgorithmImpl algo(makeMissionConfig(), makeLidarConfig(), makeDroneConfig(), *map);
    std::set<std::pair<double, double>> seen;
    const auto terminal = runUntilTerminal(algo, centerState(), 100000, seen);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::Finished);
    EXPECT_GE(seen.size(), 1u); // at least one sweep cone must have been fired first (bootstrap scan).
}

TEST(MappingAlgorithm, UnreachablePocketOfUnmappedVoxelsYieldsFinishedWithUnmappableVoxels) {
    // Same fully-boxed-in setup, but with one Unmapped voxel in the far
    // corner - far enough from the drone's cell (and every neighbor's own
    // local safety-check neighborhood) that it can never become a reachable
    // BFS candidate. anyUnmappedVoxelRemains() is a plain bounds scan
    // independent of reachability, so this must resolve to
    // FinishedWithUnmappableVoxels rather than hanging or silently
    // succeeding.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);
    const double corner = (static_cast<double>(kGridSide) - 0.5) * kResolutionCm;
    map->set(Position3D{corner * x_extent[cm], corner * y_extent[cm], corner * z_extent[cm]},
             types::VoxelOccupancy::Unmapped);

    MappingAlgorithmImpl algo(makeMissionConfig(), makeLidarConfig(), makeDroneConfig(), *map);
    std::set<std::pair<double, double>> seen;
    const auto terminal = runUntilTerminal(algo, centerState(), 100000, seen);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

TEST(MappingAlgorithm, FirstStepFromAnUnexploredMapIsAlwaysAScanNeverAMove) {
    // Bootstrap case: nothing scanned yet anywhere, so no cell can be proven
    // safe - findNextVantage must come back empty and the algorithm must
    // sweep in place rather than attempt to move through unproven territory.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Unmapped);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    MappingAlgorithmImpl algo(makeMissionConfig(), makeLidarConfig(), makeDroneConfig(), *map);
    const auto command = algo.nextStep(centerState(), nullptr);

    EXPECT_EQ(command.status, types::AlgorithmStatus::Working);
    EXPECT_FALSE(command.movement.has_value());
    ASSERT_TRUE(command.scan_orientation.has_value());
}

} // namespace
} // namespace drone_mapper
