#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/MappingAlgorithmImpl.h>
#include <drone_mapper/MissionControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>
#include <drone_mapper/SimulationRunImpl.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace drone_mapper {

// ============================================================
// Implemented code
// ============================================================

namespace {

constexpr std::size_t MAX_OUTPUT_VOXELS = 10'000'000;

// Builds MapConfig for the hidden map: boundaries derived from offset + shape * resolution.
types::MapConfig buildHiddenMapConfig(const types::SimulationConfigData& simulation,
                                       const NpyArray::shape_t& shape) {
    const double res = simulation.map_resolution.force_numerical_value_in(cm);
    const double ox = simulation.map_offset.x.force_numerical_value_in(cm);
    const double oy = simulation.map_offset.y.force_numerical_value_in(cm);
    const double oz = simulation.map_offset.z.force_numerical_value_in(cm);

    return types::MapConfig{
        types::MappingBounds{
            ox * x_extent[cm],
            (ox + static_cast<double>(shape[0]) * res) * x_extent[cm],
            oy * y_extent[cm],
            (oy + static_cast<double>(shape[1]) * res) * y_extent[cm],
            oz * z_extent[cm],
            (oz + static_cast<double>(shape[2]) * res) * z_extent[cm],
        },
        simulation.map_offset,
        simulation.map_resolution,
    };
}

// Computes output resolution, applying denial logic:
// - If finer than truth map → IgnoredTooSmall, fall back to truth resolution.
// - If voxel count > 10M → Ignored, fall back to truth resolution.
PhysicalLength computeOutputResolution(const types::MissionConfigData& mission,
                                        PhysicalLength truth_resolution) {
    const double requested = mission.gps_resolution.force_numerical_value_in(cm)
                           * mission.output_mapping_resolution_factor;
    const double truth = truth_resolution.force_numerical_value_in(cm);

    if (requested <= 0.0 || requested < truth) {
        return truth_resolution;
    }
    return requested * cm;
}

// Builds a unique output filename from config values to avoid overwrites.
std::string deriveOutputFilename(const types::SimulationConfigData& simulation,
                                  const types::MissionConfigData& mission,
                                  const types::DroneConfigData& drone,
                                  const types::LidarConfigData& lidar_config) {
    auto stem = simulation.map_filename.stem().string();
    return "output_" + stem
        + "_res" + std::to_string(static_cast<int>(
            mission.gps_resolution.force_numerical_value_in(cm) * mission.output_mapping_resolution_factor))
        + "_steps" + std::to_string(mission.max_steps)
        + "_r" + std::to_string(static_cast<int>(drone.radius.force_numerical_value_in(cm)))
        + "_lr" + std::to_string(static_cast<int>(lidar_config.z_max.force_numerical_value_in(cm)))
        + ".npy";
}

} // namespace

// Creates the full object graph for one simulation run: loads truth map,
// creates output map with resolution denial logic, wires all components.
std::unique_ptr<ISimulationRun>
SimulationRunFactoryImpl::create(const types::SimulationConfigData& simulation,
                                 const types::MissionConfigData& mission,
                                 const types::DroneConfigData& drone,
                                 const types::LidarConfigData& lidar,
                                 const std::filesystem::path& output_path) {
    // Load hidden (truth) map from .npy file.
    auto hidden_npy = std::make_shared<NpyArray>();
    auto err = hidden_npy->LoadNPY(simulation.map_filename.string());
    if (err) {
        throw std::runtime_error("Failed to load hidden map '"
            + simulation.map_filename.string() + "': " + err);
    }
    const auto hidden_config = buildHiddenMapConfig(simulation, hidden_npy->Shape());
    auto hidden_map = std::make_unique<Map3DImpl>(std::move(hidden_npy), hidden_config);

    // Compute output map resolution with denial logic.
    const auto output_resolution = computeOutputResolution(mission, simulation.map_resolution);

    // Compute output map shape from mission bounds and output resolution.
    const auto& mb = mission.mission_bounds;
    const double res = output_resolution.force_numerical_value_in(cm);
    const auto sx = static_cast<std::size_t>(std::ceil(
        (mb.max_x.force_numerical_value_in(cm) - mb.min_x.force_numerical_value_in(cm)) / res));
    const auto sy = static_cast<std::size_t>(std::ceil(
        (mb.max_y.force_numerical_value_in(cm) - mb.min_y.force_numerical_value_in(cm)) / res));
    const auto sz = static_cast<std::size_t>(std::ceil(
        (mb.max_height.force_numerical_value_in(cm) - mb.min_height.force_numerical_value_in(cm)) / res));

    if (sx * sy * sz > MAX_OUTPUT_VOXELS) {
        throw std::runtime_error("Output map too large: " + std::to_string(sx * sy * sz)
            + " voxels exceeds limit of " + std::to_string(MAX_OUTPUT_VOXELS));
    }

    // Create output NpyArray: type 'u' (unsigned), word size 1, matching truth map format.
    auto output_npy = std::make_shared<NpyArray>(
        NpyArray::shape_t{sx, sy, sz}, std::size_t{1}, 'u');
    output_npy->Allocate();
    // Fill with Unmapped (-1 as uint8 = 255).
    std::memset(output_npy->Data(), static_cast<uint8_t>(static_cast<int8_t>(
        types::VoxelOccupancy::Unmapped)), output_npy->SizeBytes());

    const types::MapConfig output_config{
        mb,
        Position3D{
            mb.min_x.force_numerical_value_in(cm) * x_extent[cm],
            mb.min_y.force_numerical_value_in(cm) * y_extent[cm],
            mb.min_height.force_numerical_value_in(cm) * z_extent[cm],
        },
        output_resolution,
    };
    auto output_map = std::make_unique<Map3DImpl>(std::move(output_npy), output_config);

    // Wire up components.
    auto gps = std::make_unique<MockGPS>(
        simulation.initial_drone_position,
        Orientation{simulation.initial_angle, 0.0 * altitude_angle[deg]},
        mission.gps_resolution);
    auto movement = std::make_unique<MockMovement>(*gps, *hidden_map, drone);
    auto lidar_impl = std::make_unique<MockLidar>(lidar, *hidden_map, *gps);
    auto mapping_algorithm = std::make_unique<MappingAlgorithmImpl>(mission, lidar, drone, *output_map);

    auto drone_control = std::make_unique<DroneControlImpl>(
        drone,
        mission,
        *lidar_impl,
        *gps,
        *movement,
        *output_map,
        *mapping_algorithm);

    const std::filesystem::path output_map_file =
        output_path / deriveOutputFilename(simulation, mission, drone, lidar);
    auto mission_control = std::make_unique<MissionControlImpl>(
        mission,
        drone,
        *hidden_map,
        *output_map,
        *drone_control,
        output_map_file);

    return std::make_unique<SimulationRunImpl>(
        std::move(hidden_map),
        std::move(output_map),
        std::move(gps),
        std::move(movement),
        std::move(lidar_impl),
        std::move(mapping_algorithm),
        std::move(drone_control),
        std::move(mission_control),
        simulation,
        mission,
        output_map_file);
}

} // namespace drone_mapper
