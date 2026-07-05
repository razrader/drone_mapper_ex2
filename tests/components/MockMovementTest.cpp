#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockMovement.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

// Component test for MockMovement. Per the spec's test list, "SimulationRun
// ... should also test your mock implementations for the GPS and the
// DroneMovement" - this file covers MockMovement's own rotate/advance/elevate
// behavior (limit checks, heading/position updates, and collision detection
// against a real hidden map) in isolation, independent of DroneControlImpl.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kMapCells = 40; // 400cm cube.

types::DroneConfigData makeDroneConfig() {
    return types::DroneConfigData{15.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

Orientation east() {
    return Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]};
}

Position3D center() {
    return Position3D{200.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]};
}

std::unique_ptr<Map3DImpl> makeEmptyMap() {
    return test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells, kResolutionCm * cm);
}

struct Fixture {
    std::unique_ptr<Map3DImpl> map = makeEmptyMap();
    MockGPS gps{center(), east(), kResolutionCm * cm};
    types::DroneConfigData drone_config = makeDroneConfig();
    MockMovement movement{gps, *map, drone_config, kResolutionCm * cm};
};

TEST(MockMovement, RotateLeftWithinLimitTurnsHeadingPositive) {
    Fixture fixture;

    const auto result = fixture.movement.rotate(types::RotationDirection::Left, 30.0 * horizontal_angle[deg]);

    EXPECT_TRUE(result.success);
    EXPECT_NEAR(fixture.gps.heading().horizontal.force_numerical_value_in(deg), 30.0, 1e-9);
}

TEST(MockMovement, RotateRightWithinLimitTurnsHeadingNegative) {
    Fixture fixture;

    const auto result = fixture.movement.rotate(types::RotationDirection::Right, 30.0 * horizontal_angle[deg]);

    EXPECT_TRUE(result.success);
    EXPECT_NEAR(fixture.gps.heading().horizontal.force_numerical_value_in(deg), -30.0, 1e-9);
}

TEST(MockMovement, RotateExceedingLimitFailsAndLeavesHeadingUnchanged) {
    Fixture fixture;

    const auto result = fixture.movement.rotate(types::RotationDirection::Left, 180.0 * horizontal_angle[deg]);

    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("exceeds max"), std::string::npos);
    EXPECT_EQ(fixture.gps.heading().horizontal, east().horizontal);
}

TEST(MockMovement, AdvanceWithinLimitMovesAlongHeading) {
    Fixture fixture;

    const auto result = fixture.movement.advance(30.0 * cm);

    EXPECT_TRUE(result.success);
    // Heading east: advancing 30cm should move +x by 30cm, y/z unchanged.
    EXPECT_NEAR(fixture.gps.position().x.force_numerical_value_in(cm),
               center().x.force_numerical_value_in(cm) + 30.0, 1e-6);
    EXPECT_EQ(fixture.gps.position().y, center().y);
    EXPECT_EQ(fixture.gps.position().z, center().z);
}

TEST(MockMovement, AdvanceExceedingLimitFailsAndDoesNotMove) {
    Fixture fixture;

    const auto result = fixture.movement.advance(999.0 * cm);

    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("exceeds max"), std::string::npos);
    EXPECT_EQ(fixture.gps.position().x, center().x);
}

TEST(MockMovement, AdvanceIntoOccupiedVoxelFailsAndDoesNotMove) {
    Fixture fixture;
    // A wall 15cm ahead of the drone, well within the 30cm requested advance.
    fixture.map->set(Position3D{215.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]},
                     types::VoxelOccupancy::Occupied);

    const auto result = fixture.movement.advance(30.0 * cm);

    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("advance failed"), std::string::npos);
    EXPECT_EQ(fixture.gps.position().x, center().x);
}

TEST(MockMovement, AdvanceSweepCatchesAnObstacleBetweenStartAndDestinationNotJustAtTheEndpoint) {
    Fixture fixture;
    // Obstacle sits partway along the path (10cm out of a 40cm advance), not
    // at the final destination - exercises checkCollision's path sampling,
    // not just a point check at the endpoint.
    fixture.map->set(Position3D{210.0 * x_extent[cm], 200.0 * y_extent[cm], 200.0 * z_extent[cm]},
                     types::VoxelOccupancy::Occupied);

    const auto result = fixture.movement.advance(40.0 * cm);

    EXPECT_FALSE(result.success);
    EXPECT_EQ(fixture.gps.position().x, center().x);
}

TEST(MockMovement, ElevateWithinLimitMovesUpAlongZ) {
    Fixture fixture;

    const auto result = fixture.movement.elevate(20.0 * cm);

    EXPECT_TRUE(result.success);
    EXPECT_NEAR(fixture.gps.position().z.force_numerical_value_in(cm),
               center().z.force_numerical_value_in(cm) + 20.0, 1e-6);
    EXPECT_EQ(fixture.gps.position().x, center().x);
    EXPECT_EQ(fixture.gps.position().y, center().y);
}

TEST(MockMovement, ElevateExceedingLimitFailsAndDoesNotMove) {
    Fixture fixture;

    const auto result = fixture.movement.elevate(500.0 * cm);

    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("exceeds max"), std::string::npos);
    EXPECT_EQ(fixture.gps.position().z, center().z);
}

TEST(MockMovement, ElevateIntoOccupiedVoxelFailsAndDoesNotMove) {
    Fixture fixture;
    fixture.map->set(Position3D{200.0 * x_extent[cm], 200.0 * y_extent[cm], 215.0 * z_extent[cm]},
                     types::VoxelOccupancy::Occupied);

    const auto result = fixture.movement.elevate(20.0 * cm);

    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("elevate failed"), std::string::npos);
    EXPECT_EQ(fixture.gps.position().z, center().z);
}

// Spec: DroneControlImpl already validates commands against the drone's own
// configured limits before ever calling MockMovement (see
// DroneControlImpl::validateMovement) - but MockMovement stands in for a
// real hardware driver, which in production could never assume an upstream
// caller already checked this, so it re-validates independently (see
// checkRotateLimit/checkAdvanceLimit/checkElevateLimit's own comment). This
// test proves that re-validation actually reads *this mission's own*
// DroneConfigData rather than some fixed/hardcoded threshold, by sweeping
// several distinct configs (not just the one Fixture above always uses) and
// checking, for each, that a command exactly at its own configured limit is
// accepted and one infinitesimally past it is rejected - i.e. MockMovement
// never accepts a movement that contradicts whatever drone config it was
// actually built with.
TEST(MockMovement, NeverAcceptsAMovementExceedingTheConfiguredDroneLimitsForAnyDroneConfig) {
    const std::vector<types::DroneConfigData> configs = {
        types::DroneConfigData{15.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm},
        types::DroneConfigData{5.0 * cm, 10.0 * horizontal_angle[deg], 15.0 * cm, 5.0 * cm},
        types::DroneConfigData{30.0 * cm, 90.0 * horizontal_angle[deg], 120.0 * cm, 80.0 * cm},
        types::DroneConfigData{1.0 * cm, 180.0 * horizontal_angle[deg], 200.0 * cm, 150.0 * cm},
    };

    for (const auto& drone_config : configs) {
        SCOPED_TRACE(::testing::Message()
                    << "max_rotate=" << drone_config.max_rotate.force_numerical_value_in(deg)
                    << " max_advance=" << drone_config.max_advance.force_numerical_value_in(cm)
                    << " max_elevate=" << drone_config.max_elevate.force_numerical_value_in(cm));

        // A large, coarse, fully-Empty map (not the tighter kMapCells/
        // kResolutionCm/center() the fixture above uses) - some configs here
        // request advances/elevations up to 200cm, so the drone needs to
        // stay comfortably clear of the map edge even after several such
        // moves in a row, or a failure would be an edge-of-map collision,
        // not the limit check this test is actually about. A fresh
        // MockMovement/GPS per config, so no config's checks or cache can
        // interfere with another's.
        constexpr double kBigResolutionCm = 100.0;
        constexpr std::size_t kBigMapCells = 60; // 6000cm cube.
        const Position3D big_center{30.0 * 100.0 * x_extent[cm], 30.0 * 100.0 * y_extent[cm],
                                    30.0 * 100.0 * z_extent[cm]};
        auto map = test_support::makeSyntheticMap(kBigMapCells, kBigMapCells, kBigMapCells, kBigResolutionCm * cm);
        MockGPS gps(big_center, east(), kBigResolutionCm * cm);
        MockMovement movement(gps, *map, drone_config, kBigResolutionCm * cm);

        const double max_rotate_deg = drone_config.max_rotate.force_numerical_value_in(deg);
        const double max_advance_cm = drone_config.max_advance.force_numerical_value_in(cm);
        const double max_elevate_cm = drone_config.max_elevate.force_numerical_value_in(cm);
        constexpr double kOverBy = 1e-3;

        EXPECT_TRUE(movement.rotate(types::RotationDirection::Left, max_rotate_deg * horizontal_angle[deg]).success)
            << "exactly at max_rotate must be accepted";
        EXPECT_FALSE(movement.rotate(types::RotationDirection::Left, (max_rotate_deg + kOverBy) * horizontal_angle[deg])
                        .success)
            << "even infinitesimally past max_rotate must be rejected";

        EXPECT_TRUE(movement.advance(max_advance_cm * cm).success) << "exactly at max_advance must be accepted";
        EXPECT_FALSE(movement.advance((max_advance_cm + kOverBy) * cm).success)
            << "even infinitesimally past max_advance must be rejected";

        EXPECT_TRUE(movement.elevate(max_elevate_cm * cm).success) << "exactly at max_elevate must be accepted";
        EXPECT_FALSE(movement.elevate((max_elevate_cm + kOverBy) * cm).success)
            << "even infinitesimally past max_elevate must be rejected";
    }
}

} // namespace
} // namespace drone_mapper
