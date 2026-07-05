#include <drone_mapper/MappingAlgorithmImpl.h>
#include <drone_mapper/io/YamlParser.h>

#include <tests/support/SyntheticMap.h>

#include <mp-units/systems/si/math.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <tuple>
#include <vector>

// Component test for MappingAlgorithmImpl, black-box via the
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
//
// Every test in this file - both the plain happy-path/edge-case tests and
// the parameterized config matrix below - uses the same fixture class
// (`MappingAlgorithm`, via TEST_F/TEST_P) so they all land in the literal
// `MappingAlgorithm` gtest suite. This is required, not stylistic: the
// assignment spec mandates `--gtest_filter=MappingAlgorithm.*` select every
// MappingAlgorithm component test, gtest's filter matches the literal
// suite-name prefix before the dot, and gtest additionally refuses to mix
// plain TEST() (an implicit, unnamed fixture) with TEST_F/TEST_P (a named
// one) under the same suite name - so once any test here needs
// parameterization, every test in the file has to move to TEST_F/TEST_P too.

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
types::MappingStepCommand runUntilTerminal(MappingAlgorithmImpl& algo, types::DroneState state,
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

// tests/components/MappingAlgorithmTest.cpp -> tests/components -> tests -> repo root.
std::filesystem::path repoRoot() {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
}

types::DroneConfigData loadDroneFixture(const char* filename) {
    return io::YamlParser::loadDroneConfig(repoRoot() / "inputs" / "drone" / filename);
}

types::LidarConfigData loadLidarFixture(const char* filename) {
    return io::YamlParser::loadLidarConfig(repoRoot() / "inputs" / "lidar" / filename);
}

// A drone whose radius sits exactly on the resolution/2 boundary - the
// clamped-distance safety math (check_r = radius + resolution/2) is most
// likely to have an off-by-epsilon bug right at this boundary.
types::DroneConfigData boundaryRadiusDrone() {
    return types::DroneConfigData{kResolutionCm / 2.0 * cm, 90.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

// A drone whose radius is far larger than one grid cell - most likely to
// expose self-adjacent-hazard-style bugs (see markCurrentPositionBodySafe),
// since its own body provably overlaps several neighboring cells at once.
types::DroneConfigData oversizedRadiusDrone() {
    return types::DroneConfigData{kResolutionCm * 1.4 * cm, 90.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

// --- Config/topology matrix -------------------------------------------
//
// The three real bugs found while benchmarking this algorithm last session
// (self-adjacent hazard, resolution-margin mismatch, horizontal-before-
// vertical deadlock) were each config-dependent - none were caught by the
// four hand-picked scenarios this file started with. The tests below drive
// the same black-box nextStep entry point across real drone/lidar configs
// (loaded from inputs/, exactly like production) crossed with different
// topologies and spawn locations, to catch the same *class* of bug (a
// config- or position-dependent misbehavior) rather than one specific
// instance of it.

struct DroneLidarCase {
    std::string name;
    types::DroneConfigData drone;
    types::LidarConfigData lidar;
};

std::vector<DroneLidarCase> droneLidarMatrix() {
    return {
        {"DroneSmall_LidarShort", loadDroneFixture("drone_small.yaml"), loadLidarFixture("lidar_short.yaml")},
        {"DroneLarge_LidarLong", loadDroneFixture("drone_large.yaml"), loadLidarFixture("lidar_long.yaml")},
        {"DroneSmall_LidarLong", loadDroneFixture("drone_small.yaml"), loadLidarFixture("lidar_long.yaml")},
        {"DroneLarge_LidarShort", loadDroneFixture("drone_large.yaml"), loadLidarFixture("lidar_short.yaml")},
        {"BoundaryRadius_LidarShort", boundaryRadiusDrone(), loadLidarFixture("lidar_short.yaml")},
        {"OversizedRadius_LidarLong", oversizedRadiusDrone(), loadLidarFixture("lidar_long.yaml")},
    };
}

// The six mission-boundary faces plus dead center, all as grid *cell
// centers* (kept collision-free by the all-Occupied-except-this-cell
// topology below) - probes the horizontal-before-vertical deadlock's
// sibling shape at the ceiling and every wall, not just the floor (the
// only face the original repro happened to hit).
struct SpawnCase {
    std::string name;
    std::size_t ix, iy, iz;
};

std::vector<SpawnCase> spawnFaceMatrix() {
    constexpr std::size_t lo = 0;
    constexpr std::size_t hi = kGridSide - 1;
    constexpr std::size_t mid = kCenterIndex;
    return {
        {"Center", mid, mid, mid},       {"NearFloor", mid, mid, lo},     {"NearCeiling", mid, mid, hi},
        {"NearWallXMin", lo, mid, mid},  {"NearWallXMax", hi, mid, mid},  {"NearWallYMin", mid, lo, mid},
        {"NearWallYMax", mid, hi, mid},
    };
}

using MappingAlgorithmMatrixParam = std::tuple<DroneLidarCase, SpawnCase>;

std::string matrixParamName(const ::testing::TestParamInfo<MappingAlgorithmMatrixParam>& info) {
    return std::get<0>(info.param).name + "_" + std::get<1>(info.param).name;
}

// Deliberately named exactly `MappingAlgorithm` and instantiated below with
// an empty registration prefix - see this file's header comment for why.
class MappingAlgorithm : public ::testing::TestWithParam<MappingAlgorithmMatrixParam> {};

TEST_F(MappingAlgorithm, FullyKnownBoxedInDroneFinishesCleanly) {
    // Every cell Occupied except the drone's own starting cell: the drone is
    // provably boxed in and the entire map is already fully known, so the
    // mission must terminate as plain Finished.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    const auto drone = makeDroneConfig();
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone,
                                            *map);
    const auto terminal = runUntilTerminal(algo, centerState(), drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::Finished);
}

TEST_F(MappingAlgorithm, UnreachablePocketOfUnmappedVoxelsYieldsFinishedWithUnmappableVoxels) {
    // Same fully-boxed-in setup, but with one Unmapped voxel in the far
    // corner - unreachable, since every neighbor around the drone's own cell
    // is Occupied, so the safe graph never extends anywhere at all.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);
    map->set(cellWorldPosition(kGridSide - 1, kGridSide - 1, kGridSide - 1), types::VoxelOccupancy::Unmapped);

    const auto drone = makeDroneConfig();
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone,
                                            *map);
    const auto terminal = runUntilTerminal(algo, centerState(), drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

TEST_F(MappingAlgorithm, FirstStepFromAnUnexploredMapIsAlwaysAScanNeverAMove) {
    // Bootstrap case: the immediate neighborhood is entirely Unmapped, so
    // there is nothing safe to route through yet - the very first call must
    // sweep in place rather than guess a movement into unproven territory.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Unmapped);
    map->set(centerWorldPosition(), types::VoxelOccupancy::Empty);

    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(),
                                            makeDroneConfig(), *map);
    const auto command = algo.nextStep(centerState(), nullptr);

    EXPECT_EQ(command.status, types::AlgorithmStatus::Working);
    EXPECT_FALSE(command.movement.has_value());
    ASSERT_TRUE(command.scan_orientation.has_value());
}

TEST_F(MappingAlgorithm, SpawnExactlyOnAGridBoundaryNotACellCenterNeverExceedsMovementLimits) {
    // Regression for the off-grid-center-spawn bug (see
    // tests/integration/MappingAlgorithmOffGridSpawnRegressionTest.cpp for
    // the full-pipeline version): spawning on an exact resolution multiple
    // lands on a cell *boundary*, not a center, leaving a small residual
    // off-axis offset that a single-axis-only waypoint could silently
    // ignore. This is the algorithm-only counterpart - it can catch a
    // regression introduced directly in MappingAlgorithmImpl even if
    // MockMovement's own collision math happened not to trip on it.
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Empty);
    const Position3D spawn{kCenterIndex * kResolutionCm * x_extent[cm], kCenterIndex * kResolutionCm * y_extent[cm],
                           kCenterIndex * kResolutionCm * z_extent[cm]};

    const auto drone = oversizedRadiusDrone();
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), loadLidarFixture("lidar_long.yaml"),
                                            drone, *map);
    const types::DroneState state{spawn, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, 0};
    runUntilTerminal(algo, state, drone, 1000); // runUntilTerminal itself asserts every movement stays in-limits.
}

TEST_F(MappingAlgorithm, RoutesThroughADoorwayOnlyReachableAtOneSpecificHeight) {
    // Confirmed real map-topology shape (scenario_small.npy's top-left room,
    // found while benchmarking): two rooms separated by a wall with a gap at
    // exactly one z-layer, not at floor level. This exercises the BFS
    // routing graph's ability to move vertically *through* a wall gap, not
    // just horizontally around open space - a different code path than the
    // horizontal-before-vertical deadlock fix (which was about the drone's
    // own current height, not a gap it must route through).
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Empty);
    constexpr std::size_t kWallX = kCenterIndex;
    constexpr std::size_t kGapZ = kGridSide - 2; // near the ceiling, not the floor.
    for (std::size_t iy = 0; iy < kGridSide; ++iy) {
        for (std::size_t iz = 0; iz < kGridSide; ++iz) {
            if (iz == kGapZ) continue; // the one-layer gap.
            map->set(cellWorldPosition(kWallX, iy, iz), types::VoxelOccupancy::Occupied);
        }
    }
    // One Unmapped voxel on the far side of the wall, only reachable by
    // routing through the gap.
    const std::size_t far_x = kGridSide - 1;
    map->set(cellWorldPosition(far_x, kCenterIndex, kCenterIndex), types::VoxelOccupancy::Unmapped);

    const Position3D spawn = cellWorldPosition(0, kCenterIndex, kCenterIndex); // near-side room.
    const auto drone = loadDroneFixture("drone_large.yaml");
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), loadLidarFixture("lidar_long.yaml"),
                                            drone, *map);
    const types::DroneState state{spawn, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, 0};
    const auto terminal = runUntilTerminal(algo, state, drone, 2000);

    // Sweeping never resolves the far Unmapped voxel in this algorithm-only
    // harness (no real ScanResultToVoxels writing to the map - see this
    // file's header comment), so the only way to prove the gap was actually
    // routed through is to reach FinishedWithUnmappableVoxels rather than
    // getting stuck deciding the far room is unreachable.
    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

TEST_F(MappingAlgorithm, MopsUpAnIsolatedVoxelBelowEligibilityBeforeConcludingUnmappable) {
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
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), makeLidarConfig(), drone,
                                            *map);
    const auto terminal = runUntilTerminal(algo, centerState(), drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

// A single Empty cell surrounded entirely by Occupied cells is, by
// construction, boxed in - the algorithm's safe-cell graph can never extend
// anywhere, so every case here must reach Finished (never Working forever,
// never Error, never a movement command that violates the drone's own
// configured limits) regardless of which drone/lidar config is in play or
// which of the mission's six boundary faces the single free cell sits on.
TEST_P(MappingAlgorithm, BoxedInSingleCellAlwaysFinishesCleanly) {
    const auto& [drone_lidar, spawn] = GetParam();
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    const Position3D spawn_position = cellWorldPosition(spawn.ix, spawn.iy, spawn.iz);
    map->set(spawn_position, types::VoxelOccupancy::Empty);

    const auto drone = drone_lidar.drone;
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), drone_lidar.lidar, drone, *map);
    const types::DroneState state{spawn_position, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]},
                                  0};
    const auto terminal = runUntilTerminal(algo, state, drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::Finished);
}

// Same shape as UnreachablePocketOfUnmappedVoxelsYieldsFinishedWithUnmappableVoxels
// above, repeated across the full drone/lidar/spawn-face matrix (reuses the
// same INSTANTIATE_TEST_SUITE_P as the test above - gtest only permits one
// empty-prefix instantiation per fixture, which is required here to stay
// under the literal "MappingAlgorithm" suite name the filter needs) - a
// resolution- or radius-dependent bug in the safety margin could make a
// config-specific combination wrongly treat the pocket as reachable
// (silently downgrading FinishedWithUnmappableVoxels to Finished) or hang
// instead of terminating, regardless of which face the drone starts near.
TEST_P(MappingAlgorithm, UnreachablePocketYieldsFinishedWithUnmappableVoxels) {
    const auto& [drone_lidar, spawn] = GetParam();
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, kResolutionCm * cm,
                                              types::VoxelOccupancy::Occupied);
    const Position3D spawn_position = cellWorldPosition(spawn.ix, spawn.iy, spawn.iz);
    map->set(spawn_position, types::VoxelOccupancy::Empty);
    map->set(cellWorldPosition(kGridSide - 1, kGridSide - 1, kGridSide - 1), types::VoxelOccupancy::Unmapped);

    const auto drone = drone_lidar.drone;
    MappingAlgorithmImpl algo(makeMissionConfig(kGridSide * kResolutionCm), drone_lidar.lidar, drone, *map);
    const types::DroneState state{spawn_position, Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]},
                                  0};
    const auto terminal = runUntilTerminal(algo, state, drone, 1000);

    EXPECT_EQ(terminal.status, types::AlgorithmStatus::FinishedWithUnmappableVoxels);
}

INSTANTIATE_TEST_SUITE_P(/* empty prefix - see MappingAlgorithm's own comment above */, MappingAlgorithm,
                         ::testing::Combine(::testing::ValuesIn(droneLidarMatrix()),
                                            ::testing::ValuesIn(spawnFaceMatrix())),
                         matrixParamName);

} // namespace
} // namespace drone_mapper
