#include <tests/support/MappingPipelineHarness.h>

#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/MappingAlgorithmImpl.h>
#include <drone_mapper/MissionControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>
#include <drone_mapper/SimulationRunImpl.h>

namespace drone_mapper::test_support {

PipelineRunOutcome runMappingPipeline(std::unique_ptr<Map3DImpl> hidden_map, std::unique_ptr<Map3DImpl> output_map,
                                      const types::MissionConfigData& mission, const types::DroneConfigData& drone,
                                      const types::LidarConfigData& lidar, Position3D spawn,
                                      HorizontalAngle initial_angle, PhysicalLength output_resolution,
                                      const std::filesystem::path& output_file) {
    auto gps = std::make_unique<MockGPS>(spawn, Orientation{initial_angle, 0.0 * altitude_angle[deg]},
                                         mission.gps_resolution);
    auto movement = std::make_unique<MockMovement>(*gps, *hidden_map, drone, output_resolution);
    auto lidar_impl = std::make_unique<MockLidar>(lidar, *hidden_map, *gps);
    auto mapping_algorithm = std::make_unique<MappingAlgorithmImpl>(mission, lidar, drone, *output_map);
    auto drone_control = std::make_unique<DroneControlImpl>(drone, mission, *lidar_impl, *gps, *movement, *output_map,
                                                            *mapping_algorithm);

    types::SimulationConfigData simulation;
    simulation.map_filename = "unused_for_pipeline_harness.npy";
    simulation.map_resolution = output_resolution;
    simulation.initial_drone_position = spawn;
    simulation.initial_angle = initial_angle;

    auto mission_control =
        std::make_unique<MissionControlImpl>(mission, drone, *hidden_map, *output_map, *drone_control, output_file);

    SimulationRunImpl run(std::move(hidden_map), std::move(output_map), std::move(gps), std::move(movement),
                          std::move(lidar_impl), std::move(mapping_algorithm), std::move(drone_control),
                          std::move(mission_control), simulation, mission, output_file);

    const auto result = run.run();

    PipelineRunOutcome outcome;
    if (!result.mission_results.empty()) {
        const auto& mr = result.mission_results.front();
        outcome.status = mr.status;
        outcome.steps = mr.steps;
        outcome.errors = mr.errors;
    }
    outcome.score = result.mission_score;
    return outcome;
}

} // namespace drone_mapper::test_support
