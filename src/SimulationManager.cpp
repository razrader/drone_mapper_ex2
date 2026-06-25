#include <drone_mapper/SimulationManager.h>
#include <drone_mapper/ErrorLogger.h>

#include <chrono>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace drone_mapper {

// Skeleton — constructor takes ownership of the run factory.
SimulationManager::SimulationManager(std::unique_ptr<ISimulationRunFactory> run_factory)
    : run_factory_(std::move(run_factory)) {
    if (!run_factory_) {
        throw std::invalid_argument("SimulationManager requires a run factory.");
    }
}

// ============================================================
// Implemented code
// ============================================================

namespace {

std::string utcTimestamp() {
    const auto now = std::chrono::system_clock::now();
    const auto time_t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    gmtime_r(&time_t, &tm);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
    return oss.str();
}

} // namespace

// Runs the cartesian product of configs, catches per-run exceptions.
// Errors are logged to disk immediately via ErrorLogger.
types::SimulationManagerReport SimulationManager::run(const types::SimulationCompositionData& composition,
                                                      const std::filesystem::path& output_path) {
    // Persistent error log — survives crashes, unlike in-memory report.
    ErrorLogger logger(output_path / "errors.log");
    std::vector<types::SimulationResult> runs;

    for (const auto& [simulation, missions] : composition.simulation_mission_groups) {
        for (const types::MissionConfigData& mission : missions) {
            for (const types::DroneConfigData& drone : composition.drones) {
                for (const types::LidarConfigData& lidar : composition.lidars) {
                    try {
                        auto sim_run = run_factory_->create(simulation, mission, drone, lidar, output_path);
                        auto result = sim_run->run();
                        // Log mission-level errors (e.g. drone step failures).
                        for (const auto& mr : result.mission_results) {
                            for (const auto& err : mr.errors) {
                                logger.log(err.code, err.message);
                            }
                        }
                        runs.push_back(std::move(result));
                    } catch (const std::exception& e) {
                        // Log factory/run exceptions (map load failure, etc.).
                        logger.log("SIMULATION_RUN_EXCEPTION", e.what());
                        types::SimulationResult error_result;
                        error_result.simulation_config = simulation;
                        error_result.mission_config = mission;
                        error_result.mission_score = -1;
                        error_result.mission_results = {types::MissionRunResult{
                            types::MissionRunStatus::Error, 0,
                            {types::ErrorRef{"SIMULATION_RUN_EXCEPTION", e.what()}},
                        }};
                        runs.push_back(std::move(error_result));
                    }
                }
            }
        }
    }

    return types::SimulationManagerReport{
        utcTimestamp(),
        "output_map_accuracy",
        {0.0, 100.0},
        -1,
        std::move(runs),
    };
}

} // namespace drone_mapper
