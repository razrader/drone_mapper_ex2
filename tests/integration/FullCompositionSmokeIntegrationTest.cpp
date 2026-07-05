#include <drone_mapper/SimulationManager.h>
#include <drone_mapper/SimulationRunFactoryImpl.h>
#include <drone_mapper/io/YamlParser.h>

#include <gtest/gtest.h>

#include <filesystem>

// Turns the ad hoc 24-config benchmark used to find/verify all three real
// bugs fixed last session (self-adjacent hazard, resolution-margin
// mismatch, horizontal-before-vertical deadlock) into a real regression
// test: drives the actual production entry point (SimulationManager +
// SimulationRunFactoryImpl, exactly like main()) over the real
// inputs/sim_compose.yaml composition - 6 missions x 2 drones x 2 lidars,
// the same real map files and configs main() itself uses - and asserts no
// combination ends in Error.
//
// max_steps is overridden down to a small budget for every mission before
// running: the real per-mission max_steps in inputs/mission/*.yaml go up to
// 10000 on real map files, and running the full budget for all 24 configs
// takes on the order of 30-45 minutes wall-clock (see PLAN.md) - fine for a
// manual benchmark, not for a test suite that should run routinely. A
// mission ending in Error (a rejected movement or an unhandled exception)
// happens immediately, long before max_steps is exhausted, so a small
// budget still catches it just as reliably while finishing in seconds; it
// just can't also prove the mission would go on to *complete* within the
// real budget, which is exactly the coverage the slower manual benchmark
// (scripts/run_scratch_regressions.sh) is for instead.

namespace drone_mapper {
namespace {

// tests/integration/FullCompositionSmokeIntegrationTest.cpp -> tests/integration -> tests -> repo root.
std::filesystem::path repoRoot() {
    return std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
}

constexpr std::size_t kSmokeMaxSteps = 200;

types::SimulationCompositionData loadCompositionWithReducedStepBudget() {
    auto composition = io::YamlParser::loadComposition(repoRoot() / "inputs" / "sim_compose.yaml");
    for (auto& [simulation, missions] : composition.simulation_mission_groups) {
        (void)simulation;
        for (auto& mission : missions) {
            mission.max_steps = kSmokeMaxSteps;
        }
    }
    return composition;
}

TEST(Integration, FullSimComposeConfigurationNeverEndsInErrorWithinASmallStepBudget) {
    const auto composition = loadCompositionWithReducedStepBudget();

    const auto output_dir = std::filesystem::temp_directory_path() / "drone_mapper_full_composition_smoke_test";
    std::filesystem::remove_all(output_dir);
    std::filesystem::create_directories(output_dir);

    SimulationManager manager(std::make_unique<SimulationRunFactoryImpl>());
    const auto report = manager.run(composition, output_dir);

    std::size_t expected_run_count = 0;
    for (const auto& [simulation, missions] : composition.simulation_mission_groups) {
        (void)simulation;
        expected_run_count += missions.size();
    }
    expected_run_count *= composition.drones.size() * composition.lidars.size();
    ASSERT_EQ(report.runs.size(), expected_run_count);

    std::size_t error_count = 0;
    for (const auto& run : report.runs) {
        for (const auto& mission_result : run.mission_results) {
            if (mission_result.status != types::MissionRunStatus::Error) {
                continue;
            }
            ++error_count;
            for (const auto& err : mission_result.errors) {
                ADD_FAILURE() << "map=" << run.simulation_config.map_filename << " mission_bounds min_x="
                             << run.mission_config.mission_bounds.min_x.force_numerical_value_in(cm)
                             << ": " << err.code << " - " << err.message;
            }
        }
    }
    EXPECT_EQ(error_count, 0u);
}

} // namespace
} // namespace drone_mapper
