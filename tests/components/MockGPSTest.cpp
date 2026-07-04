#include <drone_mapper/MockGPS.h>

#include <gtest/gtest.h>

// Component test for MockGPS. Per the spec's test list, "SimulationRun ...
// should also test your mock implementations for the GPS and the
// DroneMovement" - this file covers MockGPS's own read/write behavior in
// isolation, independent of any DroneControl/SimulationRun wiring.

namespace drone_mapper {
namespace {

Position3D somePosition() {
    return Position3D{120.0 * x_extent[cm], 45.0 * y_extent[cm], 60.0 * z_extent[cm]};
}

Orientation someHeading() {
    return Orientation{30.0 * horizontal_angle[deg], 10.0 * altitude_angle[deg]};
}

TEST(MockGPS, ConstructorReportsExactlyTheSuppliedPositionAndHeading) {
    MockGPS gps(somePosition(), someHeading(), 10.0 * cm);

    EXPECT_EQ(gps.position().x, somePosition().x);
    EXPECT_EQ(gps.position().y, somePosition().y);
    EXPECT_EQ(gps.position().z, somePosition().z);
    EXPECT_EQ(gps.heading().horizontal, someHeading().horizontal);
    EXPECT_EQ(gps.heading().altitude, someHeading().altitude);
}

TEST(MockGPS, SetPositionUpdatesLaterReads) {
    MockGPS gps(Position3D{}, someHeading(), 10.0 * cm);

    gps.setPosition(somePosition());

    EXPECT_EQ(gps.position().x, somePosition().x);
    EXPECT_EQ(gps.position().y, somePosition().y);
    EXPECT_EQ(gps.position().z, somePosition().z);
}

TEST(MockGPS, SetHeadingUpdatesLaterReadsAndLeavesPositionAlone) {
    MockGPS gps(somePosition(), Orientation{}, 10.0 * cm);

    gps.setHeading(someHeading());

    EXPECT_EQ(gps.heading().horizontal, someHeading().horizontal);
    EXPECT_EQ(gps.heading().altitude, someHeading().altitude);
    EXPECT_EQ(gps.position().x, somePosition().x);
}

// Findings.md notes this as an open question for the student to resolve: the
// constructor takes a `resolution` (per spec, "gps_resolution_cm: GPS
// expected measurement precision"), but MockGPS currently stores it and
// never applies it anywhere - position()/heading() report the exact stored
// value with no quantization or noise. This test pins down that *current*
// behavior so a future change to add resolution-based quantization is a
// deliberate, visible decision rather than a silent behavior change.
TEST(MockGPS, CurrentlyReportsExactValuesRegardlessOfConfiguredResolution) {
    const Position3D fine_grained{123.7 * x_extent[cm], 45.3 * y_extent[cm], 60.9 * z_extent[cm]};
    MockGPS gps(fine_grained, someHeading(), /*resolution=*/50.0 * cm);

    EXPECT_EQ(gps.position().x, fine_grained.x);
    EXPECT_EQ(gps.position().y, fine_grained.y);
    EXPECT_EQ(gps.position().z, fine_grained.z);
}

} // namespace
} // namespace drone_mapper
