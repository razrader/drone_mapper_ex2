#include <tests/support/MockMappingAlgorithm.h>

namespace drone_mapper::test_support {

namespace {
constexpr double kAdvanceFraction = 0.5;   // half of max_advance per advance step.
constexpr double kRotateFraction = 0.25;   // quarter of max_rotate per rotate step.
constexpr double kScanStraightDownDeg = -90.0;
constexpr std::size_t kCyclePhaseCount = 3; // advance, scan, rotate.
} // namespace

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

    const auto phase = state.step_index % kCyclePhaseCount;

    if (phase == 0) {
        // Advance forward half of max distance.
        return types::MappingStepCommand{
            types::MovementCommand{
                types::MovementCommandType::Advance,
                types::RotationDirection::Left,
                0.0 * horizontal_angle[deg],
                drone_config_.max_advance * kAdvanceFraction,
            },
            std::nullopt,
            types::AlgorithmStatus::Working,
        };
    }

    if (phase == 1) {
        // Scan straight down from current position.
        return types::MappingStepCommand{
            std::nullopt,
            Orientation{0.0 * horizontal_angle[deg], kScanStraightDownDeg * altitude_angle[deg]},
            types::AlgorithmStatus::Working,
        };
    }

    // phase == 2: rotate right by a quarter of max rotation.
    return types::MappingStepCommand{
        types::MovementCommand{
            types::MovementCommandType::Rotate,
            types::RotationDirection::Right,
            drone_config_.max_rotate * kRotateFraction,
            0.0 * cm,
        },
        std::nullopt,
        types::AlgorithmStatus::Working,
    };
}

} // namespace drone_mapper::test_support
