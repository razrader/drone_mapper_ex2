#pragma once

#include <drone_mapper/IMappingAlgorithm.h>

#include <cstddef>
#include <vector>

namespace drone_mapper::test_support {

// Scripted IMappingAlgorithm double for DroneControl component tests: replays
// a fixed sequence of MappingStepCommand, one per nextStep() call, holding on
// the last entry if called more times than scripted.
class FakeMappingAlgorithm final : public IMappingAlgorithm {
public:
    FakeMappingAlgorithm(const types::MissionConfigData& mission_config,
                        const types::LidarConfigData& lidar_config,
                        const types::DroneConfigData& drone_config,
                        const IMap3D& output_map,
                        std::vector<types::MappingStepCommand> scripted_commands);

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

    [[nodiscard]] std::size_t callCount() const;

private:
    std::vector<types::MappingStepCommand> scripted_commands_;
    std::size_t call_count_ = 0;
};

} // namespace drone_mapper::test_support
