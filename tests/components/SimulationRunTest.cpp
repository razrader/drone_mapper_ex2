#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>
#include <drone_mapper/SimulationRunImpl.h>

#include <tests/support/FakeMappingAlgorithm.h>
#include <tests/support/FakeMissionControl.h>
#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <filesystem>

// Component test for SimulationRunImpl. MissionControl's own loop behavior
// is covered by MissionControlTest.cpp - here it's replaced with
// FakeMissionControl so we isolate SimulationRun's own responsibilities:
// scoring the output map against the hidden map, inferring resolution
// request status, and assembling SimulationResult.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kMapCells = 5;

types::DroneConfigData makeDroneConfig() {
    return types::DroneConfigData{15.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

types::MissionConfigData makeMissionConfig(double gps_resolution_cm, double output_factor) {
    types::MissionConfigData mission;
    mission.max_steps = 100;
    mission.gps_resolution = gps_resolution_cm * cm;
    mission.output_mapping_resolution_factor = output_factor;
    return mission;
}

types::SimulationConfigData makeSimulationConfig(double truth_resolution_cm) {
    types::SimulationConfigData simulation;
    simulation.map_filename = "unused_for_this_test.npy";
    simulation.map_resolution = truth_resolution_cm * cm;
    simulation.initial_drone_position = Position3D{20.0 * x_extent[cm], 20.0 * y_extent[cm], 20.0 * z_extent[cm]};
    simulation.initial_angle = 0.0 * horizontal_angle[deg];
    return simulation;
}

// Assembles a full SimulationRunImpl object graph. output_resolution_cm lets
// tests independently control the output map's own resolution (to exercise
// inferResolutionStatus) without going through SimulationRunFactoryImpl's
// denial logic, which belongs to a different component.
struct Fixture {
    types::SimulationConfigData simulation_config;
    types::MissionConfigData mission_config;
    types::MissionRunResult scripted_mission_result;

    std::unique_ptr<Map3DImpl> hidden_map_raw;
    std::unique_ptr<Map3DImpl> output_map_raw;
    MockGPS gps{Position3D{20.0 * x_extent[cm], 20.0 * y_extent[cm], 20.0 * z_extent[cm]},
               Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]}, kResolutionCm * cm};
    types::DroneConfigData drone_config = makeDroneConfig();
    types::LidarConfigData lidar_config{20.0 * cm, 120.0 * cm, 2.5 * cm, 1};

    std::unique_ptr<SimulationRunImpl> run_impl;

    Fixture(double truth_resolution_cm, double gps_resolution_cm, double output_factor,
           double output_map_resolution_cm, types::VoxelOccupancy hidden_fill,
           types::VoxelOccupancy output_fill, types::MissionRunResult mission_result)
        : simulation_config(makeSimulationConfig(truth_resolution_cm)),
          mission_config(makeMissionConfig(gps_resolution_cm, output_factor)),
          scripted_mission_result(std::move(mission_result)),
          hidden_map_raw(test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells,
                                                        truth_resolution_cm * cm, hidden_fill)),
          output_map_raw(test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells,
                                                        output_map_resolution_cm * cm, output_fill)) {
        auto movement = std::make_unique<MockMovement>(gps, *hidden_map_raw, drone_config,
                                                       output_map_resolution_cm * cm);
        auto lidar = std::make_unique<MockLidar>(lidar_config, *hidden_map_raw, gps);
        auto mapping_algorithm = std::make_unique<test_support::FakeMappingAlgorithm>(
            mission_config, lidar_config, drone_config, *output_map_raw,
            std::vector<types::MappingStepCommand>{
                types::MappingStepCommand{std::nullopt, std::nullopt, types::AlgorithmStatus::Finished}});
        auto drone_control = std::make_unique<DroneControlImpl>(
            drone_config, mission_config, *lidar, gps, *movement, *output_map_raw, *mapping_algorithm);
        auto mission_control = std::make_unique<test_support::FakeMissionControl>(scripted_mission_result);

        std::unique_ptr<const IMap3D> hidden_map(std::move(hidden_map_raw));
        std::unique_ptr<IMutableMap3D> output_map(std::move(output_map_raw));

        run_impl = std::make_unique<SimulationRunImpl>(
            std::move(hidden_map), std::move(output_map), gps_owned_placeholder(),
            std::move(movement), std::move(lidar), std::move(mapping_algorithm),
            std::move(drone_control), std::move(mission_control),
            simulation_config, mission_config, "unused_output_path.npy");
    }

    // SimulationRunImpl owns its IGPS via unique_ptr, but this fixture also
    // wants to keep gps as a plain member for MockMovement/MockLidar/etc to
    // reference during construction above. Solved by giving SimulationRunImpl
    // its own separate MockGPS instance (never read by run(), which only
    // touches mission_control_ and the maps) rather than trying to share
    // ownership of the same object two ways.
    static std::unique_ptr<IGPS> gps_owned_placeholder() {
        return std::make_unique<MockGPS>(Position3D{}, Orientation{}, kResolutionCm * cm);
    }
};

TEST(SimulationRun, IdenticalHiddenAndOutputMapsScoreOneHundred) {
    Fixture fixture(/*truth_res=*/10.0, /*gps_res=*/10.0, /*factor=*/1.0, /*output_res=*/10.0,
                    types::VoxelOccupancy::Empty, types::VoxelOccupancy::Empty,
                    types::MissionRunResult{types::MissionRunStatus::Completed, 5, {}});

    const auto result = fixture.run_impl->run();
    EXPECT_DOUBLE_EQ(result.mission_score, 100.0);
}

TEST(SimulationRun, CompletelyDivergentMapsScoreZero) {
    Fixture fixture(10.0, 10.0, 1.0, 10.0, types::VoxelOccupancy::Empty, types::VoxelOccupancy::Occupied,
                    types::MissionRunResult{types::MissionRunStatus::Completed, 5, {}});

    const auto result = fixture.run_impl->run();
    EXPECT_DOUBLE_EQ(result.mission_score, 0.0);
}

TEST(SimulationRun, MissionResultFromMissionControlIsForwardedUnchanged) {
    types::MissionRunResult scripted{types::MissionRunStatus::Error, 42, {types::ErrorRef{"CODE", "msg"}}};
    Fixture fixture(10.0, 10.0, 1.0, 10.0, types::VoxelOccupancy::Empty, types::VoxelOccupancy::Empty, scripted);

    const auto result = fixture.run_impl->run();
    ASSERT_EQ(result.mission_results.size(), 1u);
    EXPECT_EQ(result.mission_results.front().status, types::MissionRunStatus::Error);
    EXPECT_EQ(result.mission_results.front().steps, 42u);
    ASSERT_EQ(result.mission_results.front().errors.size(), 1u);
    EXPECT_EQ(result.mission_results.front().errors.front().code, "CODE");
    // Per spec: a run that ends in Error must score -1 - see the dedicated
    // test below for why this can't be coincidental (identical maps here
    // would otherwise legitimately score 100).
    EXPECT_DOUBLE_EQ(result.mission_score, -1.0);
}

// Same rule as above, but with hidden/output maps that would score 0 (not
// -1) if the Error status were ignored and MapsComparison ran anyway -
// proves the -1 is forced by the Error status itself, not a coincidence of
// whatever the output map happens to contain at the moment of failure.
TEST(SimulationRun, ErrorStatusMissionScoresNegativeOneEvenWhenTheOutputMapWouldOtherwiseScoreDifferently) {
    Fixture fixture(10.0, 10.0, 1.0, 10.0, types::VoxelOccupancy::Empty, types::VoxelOccupancy::Occupied,
                    types::MissionRunResult{types::MissionRunStatus::Error, 7, {types::ErrorRef{"CODE", "msg"}}});

    const auto result = fixture.run_impl->run();
    EXPECT_DOUBLE_EQ(result.mission_score, -1.0);
}

// A bug that swapped which config gets echoed back (e.g. simulation_config
// and mission_config transposed, or a stale/default-constructed MapConfig
// returned instead of the output map's real one) wouldn't be caught by any
// of the tests above, which only look at mission_score/mission_results/
// resolution_request_status - this pins down that every other
// SimulationResult field is exactly what SimulationRunImpl was constructed
// with, not just present.
TEST(SimulationRun, ResultEchoesBackTheExactConfigsAndOutputPathItWasGivenNotStaleOrSwappedOnes) {
    Fixture fixture(/*truth_res=*/10.0, /*gps_res=*/7.0, /*factor=*/1.0, /*output_res=*/10.0,
                    types::VoxelOccupancy::Empty, types::VoxelOccupancy::Empty,
                    types::MissionRunResult{types::MissionRunStatus::Completed, 3, {}});

    const auto result = fixture.run_impl->run();

    EXPECT_EQ(result.simulation_config.map_resolution.force_numerical_value_in(cm),
             fixture.simulation_config.map_resolution.force_numerical_value_in(cm));
    EXPECT_EQ(result.simulation_config.initial_drone_position.x,
             fixture.simulation_config.initial_drone_position.x);
    EXPECT_EQ(result.mission_config.gps_resolution.force_numerical_value_in(cm),
             fixture.mission_config.gps_resolution.force_numerical_value_in(cm));
    EXPECT_EQ(result.mission_config.max_steps, fixture.mission_config.max_steps);
    EXPECT_EQ(result.output_map_file, std::filesystem::path("unused_output_path.npy"));
    EXPECT_EQ(result.output_map_config.resolution.force_numerical_value_in(cm), 10.0);
}

TEST(SimulationRun, ResolutionExactlyMatchingRequestIsAccepted) {
    // requested = gps_resolution(5) * factor(1) = 5cm, an exact 2x
    // subdivision of the 10cm truth map - inferResolutionStatus is tested
    // here in isolation from SimulationRunFactoryImpl's own denial logic
    // (see Fixture's comment), but the scenario is deliberately one the
    // real factory could actually produce too (computeOutputResolution now
    // never accepts a coarser request, only a finer one that divides
    // cleanly - see SimulationRunFactoryImplTest.cpp for that logic itself).
    Fixture fixture(10.0, 5.0, 1.0, 5.0, types::VoxelOccupancy::Empty, types::VoxelOccupancy::Empty,
                    types::MissionRunResult{types::MissionRunStatus::Completed, 1, {}});

    const auto result = fixture.run_impl->run();
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::Accepted);
}

TEST(SimulationRun, ResolutionRequestFinerThanTruthIsIgnoredTooSmall) {
    // requested = 5cm * 1 = 5cm, finer than the truth map's own 10cm.
    Fixture fixture(10.0, 5.0, 1.0, 10.0, types::VoxelOccupancy::Empty, types::VoxelOccupancy::Empty,
                    types::MissionRunResult{types::MissionRunStatus::Completed, 1, {}});

    const auto result = fixture.run_impl->run();
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::IgnoredTooSmall);
}

TEST(SimulationRun, ResolutionRequestMismatchedButNotTooSmallIsIgnored) {
    // requested = 10*5 = 50cm, but the output map's actual resolution is 10cm
    // (mismatched on purpose) and 50cm is not finer than the 10cm truth map.
    Fixture fixture(10.0, 10.0, 5.0, 10.0, types::VoxelOccupancy::Empty, types::VoxelOccupancy::Empty,
                    types::MissionRunResult{types::MissionRunStatus::Completed, 1, {}});

    const auto result = fixture.run_impl->run();
    EXPECT_EQ(result.resolution_request_status, types::ResolutionRequestStatus::Ignored);
}

} // namespace
} // namespace drone_mapper
