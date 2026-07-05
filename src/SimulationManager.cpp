#include <drone_mapper/SimulationManager.h>
#include <drone_mapper/ErrorLogger.h>
#include <drone_mapper/ScoringConstants.h>

#include <chrono>
#include <filesystem>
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
    // Output path may not exist yet (e.g. a fresh run directory passed on the
    // command line). Create it before anything below tries to open a file in it
    // (the report, eventually).
    std::filesystem::create_directories(output_path);

    // Spec ("Running the Program"): maps and error logs belong under a
    // nested output_results/ folder inside output_path, while
    // simulation_output.yaml (written by the caller, after run() returns)
    // stays directly in output_path. ISimulationRunFactory::create's
    // output_path parameter is documented only as "where to save the output
    // map" - nothing requires it to be the same directory the caller passed
    // to SimulationManager::run, so handing it this nested directory instead
    // satisfies the spec without touching that frozen interface signature.
    const std::filesystem::path results_dir = output_path / "output_results";
    std::filesystem::create_directories(results_dir);

    // Persistent error log — survives crashes, unlike in-memory report.
    ErrorLogger logger(results_dir / "errors.log");
    std::vector<types::SimulationResult> runs;

    for (const auto& [simulation, missions] : composition.simulation_mission_groups) {
        for (const types::MissionConfigData& mission : missions) {
            for (const types::DroneConfigData& drone : composition.drones) {
                for (const types::LidarConfigData& lidar : composition.lidars) {
                    try {
                        auto sim_run = run_factory_->create(simulation, mission, drone, lidar, results_dir);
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
                        error_result.mission_score = kErrorScore; // per-run sentinel (double field)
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
        {kMinScore, kMaxScore},
        kErrorScoreInt,
        std::move(runs),
    };
}

} // namespace drone_mapper
