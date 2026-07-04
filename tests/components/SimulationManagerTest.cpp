#include <drone_mapper/SimulationManager.h>

#include <tests/support/FakeSimulationRun.h>

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

namespace drone_mapper {
namespace {

types::DroneConfigData makeDroneConfig(double radius_cm) {
    return types::DroneConfigData{radius_cm * cm, 45.0 * horizontal_angle[deg], 50.0 * cm, 40.0 * cm};
}

types::LidarConfigData makeLidarConfig(double z_max_cm) {
    return types::LidarConfigData{20.0 * cm, z_max_cm * cm, 2.5 * cm, 5};
}

types::MissionConfigData makeMissionConfig(std::size_t max_steps) {
    types::MissionConfigData mission;
    mission.max_steps = max_steps;
    mission.gps_resolution = 10.0 * cm;
    mission.output_mapping_resolution_factor = 1.0;
    return mission;
}

types::SimulationResult makeSuccessResult(double score) {
    types::SimulationResult result;
    result.mission_score = score;
    result.mission_results = {types::MissionRunResult{types::MissionRunStatus::Completed, 10, {}}};
    return result;
}

std::filesystem::path freshOutputDir(const std::string& test_name) {
    const auto dir = std::filesystem::temp_directory_path() / "drone_mapper_sim_manager_test" / test_name;
    std::filesystem::remove_all(dir);
    return dir;
}

types::SimulationCompositionData makeComposition(std::size_t mission_count, std::size_t drone_count,
                                                 std::size_t lidar_count) {
    std::vector<types::MissionConfigData> missions;
    for (std::size_t i = 0; i < mission_count; ++i) {
        missions.push_back(makeMissionConfig(100 + i));
    }
    types::SimulationConfigData simulation;
    simulation.map_filename = "unused.npy";
    simulation.map_resolution = 10.0 * cm;

    types::SimulationCompositionData composition;
    composition.composition_file = "unused_composition.yaml";
    composition.simulation_mission_groups = {{simulation, missions}};
    for (std::size_t i = 0; i < drone_count; ++i) {
        composition.drones.push_back(makeDroneConfig(10.0 + static_cast<double>(i)));
    }
    for (std::size_t i = 0; i < lidar_count; ++i) {
        composition.lidars.push_back(makeLidarConfig(100.0 + static_cast<double>(i)));
    }
    return composition;
}

TEST(SimulationManager, ConstructorRejectsNullFactory) {
    EXPECT_THROW(SimulationManager(nullptr), std::invalid_argument);
}

TEST(SimulationManager, ExpandsCartesianProductOfMissionsDronesAndLidars) {
    // 2 missions * 2 drones * 2 lidars = 8 runs.
    const auto composition = makeComposition(/*missions=*/2, /*drones=*/2, /*lidars=*/2);
    std::vector<test_support::FakeSimulationRunFactory::ScriptedOutcome> outcomes;
    for (int i = 0; i < 8; ++i) {
        outcomes.push_back({makeSuccessResult(90.0), {}});
    }
    auto factory = std::make_unique<test_support::FakeSimulationRunFactory>(std::move(outcomes));
    auto* factory_ptr = factory.get();
    SimulationManager manager(std::move(factory));

    const auto report = manager.run(composition, freshOutputDir("cartesian_product"));

    EXPECT_EQ(factory_ptr->calls().size(), 8u);
    EXPECT_EQ(report.runs.size(), 8u);
}

TEST(SimulationManager, ReportCarriesFixedMetricAndScoreRangeMetadata) {
    const auto composition = makeComposition(1, 1, 1);
    auto factory = std::make_unique<test_support::FakeSimulationRunFactory>(
        std::vector<test_support::FakeSimulationRunFactory::ScriptedOutcome>{{makeSuccessResult(75.0), {}}});
    SimulationManager manager(std::move(factory));

    const auto report = manager.run(composition, freshOutputDir("report_metadata"));

    EXPECT_EQ(report.metric, "output_map_accuracy");
    EXPECT_EQ(report.error_score, -1);
    EXPECT_DOUBLE_EQ(std::get<0>(report.score_range), 0.0);
    EXPECT_DOUBLE_EQ(std::get<1>(report.score_range), 100.0);
}

TEST(SimulationManager, FactoryExceptionOnOneScenarioScoresNegativeOneAndContinuesToTheNext) {
    const auto composition = makeComposition(/*missions=*/2, 1, 1);
    auto factory = std::make_unique<test_support::FakeSimulationRunFactory>(
        std::vector<test_support::FakeSimulationRunFactory::ScriptedOutcome>{
            {std::nullopt, "map file not found"},
            {makeSuccessResult(88.0), {}},
        });
    auto* factory_ptr = factory.get();
    SimulationManager manager(std::move(factory));

    const auto report = manager.run(composition, freshOutputDir("factory_exception"));

    ASSERT_EQ(report.runs.size(), 2u);
    EXPECT_EQ(factory_ptr->calls().size(), 2u) << "one scenario failing must not abort the remaining ones";

    EXPECT_DOUBLE_EQ(report.runs[0].mission_score, -1.0);
    ASSERT_EQ(report.runs[0].mission_results.size(), 1u);
    EXPECT_EQ(report.runs[0].mission_results.front().status, types::MissionRunStatus::Error);
    ASSERT_EQ(report.runs[0].mission_results.front().errors.size(), 1u);
    EXPECT_EQ(report.runs[0].mission_results.front().errors.front().code, "SIMULATION_RUN_EXCEPTION");
    EXPECT_NE(report.runs[0].mission_results.front().errors.front().message.find("map file not found"),
              std::string::npos);

    EXPECT_DOUBLE_EQ(report.runs[1].mission_score, 88.0);
}

TEST(SimulationManager, CreatesOutputDirectoryAndWritesErrorLog) {
    const auto composition = makeComposition(1, 1, 1);
    const auto output_dir = freshOutputDir("output_dir_and_log");
    ASSERT_FALSE(std::filesystem::exists(output_dir));

    auto factory = std::make_unique<test_support::FakeSimulationRunFactory>(
        std::vector<test_support::FakeSimulationRunFactory::ScriptedOutcome>{{std::nullopt, "boom"}});
    SimulationManager manager(std::move(factory));
    const auto report = manager.run(composition, output_dir);

    EXPECT_EQ(report.runs.size(), 1u);
    EXPECT_TRUE(std::filesystem::exists(output_dir));
    // Spec ("Running the Program"): maps and error logs belong under a
    // nested output_results/ folder inside output_path - see the
    // OutputResultsFolder* tests below for the full regression coverage.
    const auto log_path = output_dir / "output_results" / "errors.log";
    ASSERT_TRUE(std::filesystem::exists(log_path));

    std::ifstream log_file(log_path);
    std::ostringstream contents;
    contents << log_file.rdbuf();
    EXPECT_NE(contents.str().find("boom"), std::string::npos);
}

// Regression coverage for the §2/output-format finding: maps and the error
// log must live under output_path/output_results/, not flat in output_path
// (simulation_output.yaml itself, written by the caller after run()
// returns, correctly stays directly in output_path and isn't covered here).
TEST(SimulationManager, OutputResultsFolderHoldsTheErrorLogNotTheBareOutputPath) {
    const auto composition = makeComposition(1, 1, 1);
    const auto output_dir = freshOutputDir("output_results_error_log");

    auto factory = std::make_unique<test_support::FakeSimulationRunFactory>(
        std::vector<test_support::FakeSimulationRunFactory::ScriptedOutcome>{{std::nullopt, "boom"}});
    SimulationManager manager(std::move(factory));
    const auto report = manager.run(composition, output_dir);
    (void)report;

    EXPECT_TRUE(std::filesystem::exists(output_dir / "output_results" / "errors.log"));
    EXPECT_FALSE(std::filesystem::exists(output_dir / "errors.log"))
        << "errors.log must not also be written flat into output_path";
}

TEST(SimulationManager, PassesTheOutputResultsSubfolderToTheRunFactoryForMapOutput) {
    // ISimulationRunFactory::create's output_path parameter is where map
    // output files get saved (see SimulationRunFactoryImpl/MissionControlImpl)
    // - it must be output_path/output_results, not the bare output_path,
    // so output_scenario_*.npy files land under the required subfolder too.
    const auto composition = makeComposition(1, 1, 1);
    const auto output_dir = freshOutputDir("output_results_factory_arg");

    auto factory = std::make_unique<test_support::FakeSimulationRunFactory>(
        std::vector<test_support::FakeSimulationRunFactory::ScriptedOutcome>{{makeSuccessResult(90.0), {}}});
    auto* factory_ptr = factory.get();
    SimulationManager manager(std::move(factory));
    const auto report = manager.run(composition, output_dir);
    (void)report;

    ASSERT_EQ(factory_ptr->calls().size(), 1u);
    EXPECT_EQ(factory_ptr->calls().front().output_path, output_dir / "output_results");
}

} // namespace
} // namespace drone_mapper
