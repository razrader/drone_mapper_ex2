#pragma once

// Test-only double for the spec's second required integration test
// ("Integration test of all components, but with a mock algorithm") - a
// fixed, deterministic advance/scan/rotate cycle that exercises the full
// pipeline without depending on the real algorithm's (much more complex)
// behavior, so a bug injected into MappingAlgorithmImpl doesn't also fail
// this test.

#include <drone_mapper/IMappingAlgorithm.h>

#include <cstddef>

namespace drone_mapper::test_support {

// Repeats advance -> scan -> rotate for 10 steps, then finishes.
class MockMappingAlgorithm final : public IMappingAlgorithm {
public:
    using IMappingAlgorithm::IMappingAlgorithm;

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

private:
    static constexpr std::size_t MAX_STEPS = 10;
};

} // namespace drone_mapper::test_support
