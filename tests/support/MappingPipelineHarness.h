#pragma once

#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/types/DroneTypes.h>
#include <drone_mapper/types/LidarTypes.h>
#include <drone_mapper/types/MissionTypes.h>
#include <drone_mapper/types/SimulationTypes.h>

#include <filesystem>
#include <memory>
#include <vector>

namespace drone_mapper::test_support {

struct PipelineRunOutcome {
    types::MissionRunStatus status = types::MissionRunStatus::Error;
    std::size_t steps = 0;
    double score = 0.0;
    std::vector<types::ErrorRef> errors{};
};

// Drives one full mission through the real production pipeline - real
// MockGPS/MockMovement/MockLidar/DroneControlImpl/MissionControlImpl/
// SimulationRunImpl wired around the production MappingAlgorithmImpl,
// exactly like SimulationRunFactoryImpl does - so matrix tests can vary
// drone/lidar/mission/map/spawn/resolution without repeating the wiring
// boilerplate. `output_resolution` is what MockMovement is told about (see
// MockMovement's own constructor comment on the resolution-margin-mismatch
// bug this guards against) - always pass the *output* map's own resolution,
// not the hidden map's, since they may legitimately differ.
[[nodiscard]] PipelineRunOutcome runMappingPipeline(std::unique_ptr<Map3DImpl> hidden_map,
                                                    std::unique_ptr<Map3DImpl> output_map,
                                                    const types::MissionConfigData& mission,
                                                    const types::DroneConfigData& drone,
                                                    const types::LidarConfigData& lidar, Position3D spawn,
                                                    HorizontalAngle initial_angle, PhysicalLength output_resolution,
                                                    const std::filesystem::path& output_file);

} // namespace drone_mapper::test_support
