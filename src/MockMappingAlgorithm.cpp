// *** MOCK — for integration testing only. ***
// The real algorithm template is in MappingAlgorithmImpl.cpp.
// This file provides a deterministic 10-step sequence (advance → scan → rotate)
// to validate the full simulation pipeline without a real mapping strategy.

#include <drone_mapper/MockMappingAlgorithm.h>

namespace drone_mapper {

// ============================================================
// Implemented code (MOCK — not the real algorithm)
// ============================================================

// MOCK: cycles advance → scan → rotate for 10 steps, then finishes.
types::MappingStepCommand MockMappingAlgorithm::nextStep(const types::DroneState& state,
                                                          const types::LidarScanResult* latest_scan) {
    (void)latest_scan;

    if (state.step_index >= MAX_STEPS) {
        return types::MappingStepCommand{
            std::nullopt,
            std::nullopt,
            types::AlgorithmStatus::Finished,
        };
    }

    const auto phase = state.step_index % 3;

    if (phase == 0) {
        // Advance forward half of max distance.
        return types::MappingStepCommand{
            types::MovementCommand{
                types::MovementCommandType::Advance,
                types::RotationDirection::Left,
                0.0 * horizontal_angle[deg],
                drone_config_.max_advance * 0.5,
            },
            std::nullopt,
            types::AlgorithmStatus::Working,
        };
    }

    if (phase == 1) {
        // Scan straight down from current position.
        return types::MappingStepCommand{
            std::nullopt,
            Orientation{0.0 * horizontal_angle[deg], -90.0 * altitude_angle[deg]},
            types::AlgorithmStatus::Working,
        };
    }

    // phase == 2: rotate right by a quarter of max rotation.
    return types::MappingStepCommand{
        types::MovementCommand{
            types::MovementCommandType::Rotate,
            types::RotationDirection::Right,
            drone_config_.max_rotate * 0.25,
            0.0 * cm,
        },
        std::nullopt,
        types::AlgorithmStatus::Working,
    };
}

} // namespace drone_mapper
