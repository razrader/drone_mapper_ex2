#include <drone_mapper/SimulationRunImpl.h>

#include <drone_mapper/MapsComparison.h>
#include <drone_mapper/ScoringConstants.h>

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace drone_mapper {

// Skeleton — constructor owns the full object graph for one run.
SimulationRunImpl::SimulationRunImpl(std::unique_ptr<const IMap3D> hidden_map,
                                     std::unique_ptr<IMutableMap3D> output_map,
                                     std::unique_ptr<IGPS> gps,
                                     std::unique_ptr<IDroneMovement> movement,
                                     std::unique_ptr<ILidar> lidar,
                                     std::unique_ptr<IMappingAlgorithm> mapping_algorithm,
                                     std::unique_ptr<IDroneControl> drone_control,
                                     std::unique_ptr<IMissionControl> mission_control,
                                     types::SimulationConfigData simulation_config,
                                     types::MissionConfigData mission_config,
                                     std::filesystem::path output_map_file)
    : hidden_map_(std::move(hidden_map)),
      output_map_(std::move(output_map)),
      gps_(std::move(gps)),
      movement_(std::move(movement)),
      lidar_(std::move(lidar)),
      mapping_algorithm_(std::move(mapping_algorithm)),
      drone_control_(std::move(drone_control)),
      mission_control_(std::move(mission_control)),
      simulation_config_(std::move(simulation_config)),
      mission_config_(std::move(mission_config)),
      output_map_file_(std::move(output_map_file)) {
    if (!hidden_map_ ||
        !output_map_ ||
        !gps_ ||
        !movement_ ||
        !lidar_ ||
        !mapping_algorithm_ ||
        !drone_control_ ||
        !mission_control_) {
        throw std::invalid_argument("SimulationRunImpl requires injected dependencies.");
    }
}

// ============================================================
// Implemented code
// ============================================================

namespace {
constexpr double kResolutionEqualityEpsilonCm = 1e-9;
} // namespace

// Infers whether the factory accepted or denied the requested output resolution.
types::ResolutionRequestStatus inferResolutionStatus(
        const types::MissionConfigData& mission,
        const types::SimulationConfigData& simulation,
        PhysicalLength actual_resolution) {
    const double requested = mission.gps_resolution.force_numerical_value_in(cm)
                           * mission.output_mapping_resolution_factor;
    const double actual = actual_resolution.force_numerical_value_in(cm);
    const double truth = simulation.map_resolution.force_numerical_value_in(cm);

    if (std::abs(requested - actual) < kResolutionEqualityEpsilonCm) {
        return types::ResolutionRequestStatus::Accepted;
    }
    if (requested > 0.0 && requested < truth) {
        return types::ResolutionRequestStatus::IgnoredTooSmall;
    }
    return types::ResolutionRequestStatus::Ignored;
}

// Runs the mission, scores the output map against hidden map, assembles result.
types::SimulationResult SimulationRunImpl::run() {
    auto mission_result = mission_control_->runMission();

    // Per spec: "if an error occurs during the run and the simulator can
    // continue to the next scenario, the failed scenario should get the
    // score -1". A mission that ran and ended in Error (e.g. a rejected
    // movement) is exactly that case, not just a factory/construction-level
    // exception (SimulationManager.cpp's own catch block already handles
    // that earlier case) - comparing whatever partial output map existed at
    // the moment of failure would silently misreport a real error as a
    // (typically low, but not -1) score.
    double score = kErrorScore;
    if (mission_result.status != types::MissionRunStatus::Error) {
        const auto scores = MapsComparison::compare(*hidden_map_, {output_map_.get()});
        score = scores.empty() ? kMinScore : scores[0];
    }

    const auto resolution_status = inferResolutionStatus(
        mission_config_, simulation_config_, output_map_->getMapConfig().resolution);

    return types::SimulationResult{
        simulation_config_,
        mission_config_,
        resolution_status,
        {std::move(mission_result)},
        output_map_file_,
        output_map_->getMapConfig(),
        score,
    };
}

} // namespace drone_mapper
