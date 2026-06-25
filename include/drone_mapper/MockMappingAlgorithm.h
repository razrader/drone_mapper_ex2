#pragma once

// *** MOCK — for integration testing only. ***
// The real algorithm template is in MappingAlgorithmImpl.h / MappingAlgorithmImpl.cpp.
// This mock exercises the full pipeline (movement, scanning, rotation) with a
// fixed 10-step cycle so that other components can be validated end-to-end.

#include <drone_mapper/IMappingAlgorithm.h>

#include <cstddef>

namespace drone_mapper {

// MOCK algorithm — NOT the real mapping algorithm.
// Repeats advance → scan → rotate for 10 steps, then finishes.
// See MappingAlgorithmImpl for the real implementation stub.
class MockMappingAlgorithm final : public IMappingAlgorithm {
public:
    using IMappingAlgorithm::IMappingAlgorithm;

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

private:
    static constexpr std::size_t MAX_STEPS = 10;
};

} // namespace drone_mapper
