#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/ScanResultToVoxels.h>

#include <cmath>
#include <utility>

namespace drone_mapper {

DroneControlImpl::DroneControlImpl(types::DroneConfigData drone,
                                   types::MissionConfigData mission,
                                   ILidar& lidar,
                                   IGPS& gps,
                                   IDroneMovement& movement,
                                   IMutableMap3D& output_map,
                                   IMappingAlgorithm& mapping_algorithm)
    : drone_(std::move(drone)),
      mission_(std::move(mission)),
      lidar_(lidar),
      gps_(gps),
      movement_(movement),
      output_map_(output_map),
      mapping_algorithm_(mapping_algorithm) {}

// Skeleton — reads current GPS state.
types::DroneState DroneControlImpl::state() const {
    return types::DroneState{gps_.position(), gps_.heading(), step_index_};
}

// ============================================================
// Implemented code
// ============================================================

namespace {

// Validates movement command against drone physical limits.
std::string validateMovement(const types::MovementCommand& cmd, const types::DroneConfigData& drone) {
    switch (cmd.type) {
    case types::MovementCommandType::Rotate:
        if (cmd.angle.force_numerical_value_in(deg) > drone.max_rotate.force_numerical_value_in(deg)) {
            return "rotation angle " + std::to_string(cmd.angle.force_numerical_value_in(deg))
                + " exceeds max " + std::to_string(drone.max_rotate.force_numerical_value_in(deg));
        }
        break;
    case types::MovementCommandType::Advance:
        if (std::abs(cmd.distance.force_numerical_value_in(cm)) > drone.max_advance.force_numerical_value_in(cm)) {
            return "advance distance " + std::to_string(cmd.distance.force_numerical_value_in(cm))
                + " exceeds max " + std::to_string(drone.max_advance.force_numerical_value_in(cm));
        }
        break;
    case types::MovementCommandType::Elevate:
        if (std::abs(cmd.distance.force_numerical_value_in(cm)) > drone.max_elevate.force_numerical_value_in(cm)) {
            return "elevate distance " + std::to_string(cmd.distance.force_numerical_value_in(cm))
                + " exceeds max " + std::to_string(drone.max_elevate.force_numerical_value_in(cm));
        }
        break;
    case types::MovementCommandType::Hover:
        break;
    }
    return {};
}

} // namespace

// Executes one simulation step: ask algorithm, move, scan.
types::DroneStepResult DroneControlImpl::step() {
    const auto current_state = state();

    // NOTE: We always pass nullptr for latest_scan. The algorithm can read
    // scan results from the output map. See PLAN.md "Design Decisions" —
    // this may change if raw scan precision is needed.
    const auto command = mapping_algorithm_.nextStep(current_state, nullptr);

    if (command.status == types::AlgorithmStatus::Finished
        || command.status == types::AlgorithmStatus::FinishedWithUnmappableVoxels) {
        return types::DroneStepResult{types::DroneStepStatus::Completed, {}};
    }

    if (command.movement.has_value()) {
        const auto& mov = *command.movement;

        const auto validation_error = validateMovement(mov, drone_);
        if (!validation_error.empty()) {
            return types::DroneStepResult{types::DroneStepStatus::Error, validation_error};
        }

        types::MovementResult result{true, {}};
        switch (mov.type) {
        case types::MovementCommandType::Rotate:
            result = movement_.rotate(mov.rotation, mov.angle);
            break;
        case types::MovementCommandType::Advance:
            result = movement_.advance(mov.distance);
            break;
        case types::MovementCommandType::Elevate:
            result = movement_.elevate(mov.distance);
            break;
        case types::MovementCommandType::Hover:
            break;
        }

        if (!result) {
            return types::DroneStepResult{types::DroneStepStatus::Error, result.message};
        }

        // POTENTIAL ENHANCEMENT: successful movement proves traversed voxels are
        // empty. Currently only scans update the output map. See PLAN.md
        // "Movement-based map inference".
    }

    if (command.scan_orientation.has_value()) {
        const auto scan_result = lidar_.scan(*command.scan_orientation);
        ScanResultToVoxels::applyToMap(output_map_, gps_.position(), gps_.heading(),
                                       scan_result, lidar_.config());
    }

    ++step_index_;
    return types::DroneStepResult{types::DroneStepStatus::Continue, {}};
}

} // namespace drone_mapper
