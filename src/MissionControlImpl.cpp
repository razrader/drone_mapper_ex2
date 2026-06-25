#include <drone_mapper/MissionControlImpl.h>

#include <utility>

namespace drone_mapper {

// Skeleton — constructor wires dependencies.
MissionControlImpl::MissionControlImpl(types::MissionConfigData mission,
                                       types::DroneConfigData drone,
                                       const IMap3D& hidden_map,
                                       IMutableMap3D& output_map,
                                       IDroneControl& drone_control,
                                       std::filesystem::path output_map_file)
    : mission_(std::move(mission)),
      drone_(std::move(drone)),
      hidden_map_(hidden_map),
      output_map_(output_map),
      drone_control_(drone_control),
      output_map_file_(std::move(output_map_file)) {}

// ============================================================
// Implemented code
// ============================================================

// Runs the mission loop: steps the drone until completion, error, or budget.
types::MissionRunResult MissionControlImpl::runMission() {
    types::MissionRunStatus status = types::MissionRunStatus::Completed;
    std::size_t steps = 0;
    std::vector<types::ErrorRef> errors;

    while (steps < mission_.max_steps) {
        const auto result = drone_control_.step();

        if (result.status == types::DroneStepStatus::Error) {
            status = types::MissionRunStatus::Error;
            errors.push_back(types::ErrorRef{"DRONE_STEP_ERROR", result.message});
            break;
        }

        if (result.status == types::DroneStepStatus::Completed) {
            break;
        }

        ++steps;
    }

    if (steps >= mission_.max_steps) {
        status = types::MissionRunStatus::MaxSteps;
    }

    output_map_.save(output_map_file_);
    return types::MissionRunResult{status, steps, std::move(errors)};
}

} // namespace drone_mapper
