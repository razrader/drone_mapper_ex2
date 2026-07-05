#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/ScanResultToVoxels.h>

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>

namespace drone_mapper {

namespace {

// Thin, algorithm-agnostic trajectory trace: one JSON line per step() call
// with the position/command/scan-result actually executed. Gated by
// DRONE_CONTROL_DEBUG_TRACE (unset by default, a single cached getenv read
// when disabled). Complements (doesn't replace) any algorithm-internal
// reasoning trace - DroneControlImpl only sees the external interface
// (state, issued command, scan result), not why the algorithm chose it.
void traceStep(const types::DroneState& state, const types::MappingStepCommand& command,
               const types::LidarScanResult* scan_result) {
    static const char* const path = std::getenv("DRONE_CONTROL_DEBUG_TRACE");
    if (path == nullptr) {
        return;
    }
    std::ostringstream oss;
    oss.precision(17);
    oss << "{\"step\":" << state.step_index
        << ",\"pos\":[" << state.position.x.force_numerical_value_in(cm) << ","
        << state.position.y.force_numerical_value_in(cm) << ","
        << state.position.z.force_numerical_value_in(cm) << "]"
        << ",\"heading_deg\":" << state.heading.horizontal.force_numerical_value_in(deg)
        << ",\"status\":" << static_cast<int>(command.status);
    if (command.movement.has_value()) {
        oss << ",\"movement_type\":" << static_cast<int>(command.movement->type)
            << ",\"movement_distance_cm\":" << command.movement->distance.force_numerical_value_in(cm)
            << ",\"movement_angle_deg\":" << command.movement->angle.force_numerical_value_in(deg);
    }
    if (command.scan_orientation.has_value()) {
        oss << ",\"scanned\":true,\"scan_hits\":" << (scan_result != nullptr ? scan_result->size() : 0);
    }
    oss << "}";
    std::ofstream out(path, std::ios::app);
    out << oss.str() << "\n";
}

} // namespace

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
        traceStep(current_state, command, nullptr);
        return types::DroneStepResult{types::DroneStepStatus::Completed, {}};
    }

    if (command.movement.has_value()) {
        const auto& mov = *command.movement;

        const auto validation_error = validateMovement(mov, drone_);
        if (!validation_error.empty()) {
            traceStep(current_state, command, nullptr);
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
            // A rejected movement is not treated as mission-fatal: the
            // algorithm's own belief-based safety check and MockMovement's
            // real-physics check are structurally allowed to disagree
            // whenever the output map's resolution differs from the truth
            // map's (each check_r is internally consistent for its own
            // sampling grid, but the grids differ) - see algorithm.md's
            // "self-adjacent hazard" / belief-vs-reality investigation.
            // Treated like a no-op step (same as Hover): the drone's
            // position/heading are genuinely unchanged, and each algorithm
            // detects this itself (comparing the next call's live state
            // against what it expected) to discard any now-stale queued
            // plan rather than blindly continuing it.
            traceStep(current_state, command, nullptr);
            ++step_index_;
            return types::DroneStepResult{types::DroneStepStatus::Continue, {}};
        }

        // POTENTIAL ENHANCEMENT: successful movement proves traversed voxels are
        // empty. Currently only scans update the output map. See PLAN.md
        // "Movement-based map inference".
    }

    if (command.scan_orientation.has_value()) {
        const auto scan_result = lidar_.scan(*command.scan_orientation);
        ScanResultToVoxels::applyToMap(output_map_, gps_.position(), gps_.heading(),
                                       scan_result, lidar_.config());
        traceStep(current_state, command, &scan_result);
    } else {
        traceStep(current_state, command, nullptr);
    }

    ++step_index_;
    return types::DroneStepResult{types::DroneStepStatus::Continue, {}};
}

} // namespace drone_mapper
