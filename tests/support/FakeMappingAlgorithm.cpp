#include <tests/support/FakeMappingAlgorithm.h>

#include <stdexcept>

namespace drone_mapper::test_support {

FakeMappingAlgorithm::FakeMappingAlgorithm(const types::MissionConfigData& mission_config,
                                          const types::LidarConfigData& lidar_config,
                                          const types::DroneConfigData& drone_config,
                                          const IMap3D& output_map,
                                          std::vector<types::MappingStepCommand> scripted_commands)
    : IMappingAlgorithm(mission_config, lidar_config, drone_config, output_map),
      scripted_commands_(std::move(scripted_commands)) {
    if (scripted_commands_.empty()) {
        throw std::invalid_argument("FakeMappingAlgorithm requires at least one scripted command.");
    }
}

types::MappingStepCommand FakeMappingAlgorithm::nextStep(const types::DroneState&,
                                                         const types::LidarScanResult*) {
    const auto index = call_count_ < scripted_commands_.size() ? call_count_ : scripted_commands_.size() - 1;
    ++call_count_;
    return scripted_commands_[index];
}

std::size_t FakeMappingAlgorithm::callCount() const {
    return call_count_;
}

} // namespace drone_mapper::test_support
