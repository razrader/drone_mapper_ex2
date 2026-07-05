#include <drone_mapper/MissionControlImpl.h>

#include <tests/support/FakeDroneControl.h>
#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <filesystem>

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kMapCells = 5;

types::DroneConfigData makeDroneConfig() {
    return types::DroneConfigData{15.0 * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

std::filesystem::path outputPathFor(const std::string& test_name) {
    const auto dir = std::filesystem::temp_directory_path() / "drone_mapper_mission_control_test";
    std::filesystem::create_directories(dir);
    return dir / (test_name + ".npy");
}

struct Fixture {
    types::MissionConfigData mission;
    std::unique_ptr<Map3DImpl> hidden_map = test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells,
                                                                           kResolutionCm * cm);
    std::unique_ptr<Map3DImpl> output_map = test_support::makeSyntheticMap(kMapCells, kMapCells, kMapCells,
                                                                           kResolutionCm * cm,
                                                                           types::VoxelOccupancy::Unmapped);
    std::filesystem::path output_file;
    std::unique_ptr<test_support::FakeDroneControl> drone_control;
    std::unique_ptr<MissionControlImpl> mission_control;

    Fixture(std::size_t max_steps, std::vector<types::DroneStepResult> scripted_results,
           const std::string& test_name) {
        mission.max_steps = max_steps;
        mission.gps_resolution = kResolutionCm * cm;
        mission.output_mapping_resolution_factor = 1.0;
        output_file = outputPathFor(test_name);
        std::filesystem::remove(output_file);
        drone_control = std::make_unique<test_support::FakeDroneControl>(std::move(scripted_results));
        mission_control = std::make_unique<MissionControlImpl>(
            mission, makeDroneConfig(), *hidden_map, *output_map, *drone_control, output_file);
    }
};

TEST(MissionControl, CompletesBeforeMaxStepsStopsAtCompletedWithoutOvercounting) {
    Fixture fixture(/*max_steps=*/10,
                   {
                       types::DroneStepResult{types::DroneStepStatus::Continue, {}},
                       types::DroneStepResult{types::DroneStepStatus::Continue, {}},
                       types::DroneStepResult{types::DroneStepStatus::Completed, {}},
                   },
                   "completes_before_max_steps");

    const auto result = fixture.mission_control->runMission();
    EXPECT_EQ(result.status, types::MissionRunStatus::Completed);
    EXPECT_EQ(result.steps, 2u); // the Completed-returning call itself must not be counted as a step.
    EXPECT_TRUE(result.errors.empty());
}

TEST(MissionControl, DroneStepErrorStopsMissionAndRecordsError) {
    Fixture fixture(/*max_steps=*/10,
                   {
                       types::DroneStepResult{types::DroneStepStatus::Continue, {}},
                       types::DroneStepResult{types::DroneStepStatus::Error, "collision detected"},
                   },
                   "drone_step_error");

    const auto result = fixture.mission_control->runMission();
    EXPECT_EQ(result.status, types::MissionRunStatus::Error);
    EXPECT_EQ(result.steps, 1u);
    ASSERT_EQ(result.errors.size(), 1u);
    EXPECT_EQ(result.errors.front().message, "collision detected");
}

// Boundary case for the step-count off-by-one already pinned down by
// DroneStepErrorStopsMissionAndRecordsError (which errors on the *second*
// call): an error on the very *first* call must report steps==0, not 1 -
// the erroring call itself is never counted as a completed step, the same
// rule as the Completed-status case above, just at the zero boundary.
TEST(MissionControl, DroneStepErrorOnTheVeryFirstCallReportsZeroSteps) {
    Fixture fixture(/*max_steps=*/10,
                   {
                       types::DroneStepResult{types::DroneStepStatus::Error, "immediate failure"},
                   },
                   "drone_step_error_on_first_call");

    const auto result = fixture.mission_control->runMission();
    EXPECT_EQ(result.status, types::MissionRunStatus::Error);
    EXPECT_EQ(result.steps, 0u);
    ASSERT_EQ(result.errors.size(), 1u);
    EXPECT_EQ(result.errors.front().message, "immediate failure");
}

TEST(MissionControl, ExhaustingMaxStepsWithoutCompletingReportsMaxSteps) {
    Fixture fixture(/*max_steps=*/4,
                   {types::DroneStepResult{types::DroneStepStatus::Continue, {}}}, // repeats forever, never completes.
                   "exhausts_max_steps");

    const auto result = fixture.mission_control->runMission();
    EXPECT_EQ(result.status, types::MissionRunStatus::MaxSteps);
    EXPECT_EQ(result.steps, 4u);
    EXPECT_EQ(fixture.drone_control->callCount(), 4u);
}

TEST(MissionControl, OutputMapIsSavedRegardlessOfOutcome) {
    Fixture fixture(/*max_steps=*/10,
                   {types::DroneStepResult{types::DroneStepStatus::Error, "boom"}},
                   "output_map_saved_on_error");

    ASSERT_FALSE(std::filesystem::exists(fixture.output_file));
    const auto result = fixture.mission_control->runMission();
    EXPECT_EQ(result.status, types::MissionRunStatus::Error);
    EXPECT_TRUE(std::filesystem::exists(fixture.output_file));
}

} // namespace
} // namespace drone_mapper
