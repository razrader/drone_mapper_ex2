#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <drone_mapper/DroneControlImpl.h>
#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/MappingAlgorithmImpl.h>
#include <drone_mapper/MissionControlImpl.h>
#include <drone_mapper/MockGPS.h>
#include <drone_mapper/MockLidar.h>
#include <drone_mapper/MockMovement.h>
#include <drone_mapper/SimulationRunImpl.h>

#include <algorithm>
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

// Builds MapConfig for the hidden map. The hidden map's raw .npy data is
// already laid out in world coordinates - its own index 0 already
// corresponds to world 0, so it needs no offset applied to itself here.
// map_axes_offset instead describes how to translate *external* coordinates
// authored in the map's local frame (initial_drone_position, mission
// boundaries - see YamlParser.cpp's applyOffset) into that same world frame,
// via world = local + offset, applied once to those external coordinates
// only. Applying map_offset a second time here (to the hidden map's own
// placement) would cancel that translation when the (already-shifted) drone
// position is looked up against it - confirmed against the course-provided
// scenario_house.npy map: with the offset applied here too, the documented
// drone start position resolved to a point deep inside the map's solid
// ground block; with it removed, the same position resolves to open space
// with exactly the "4 voxel gap to the edges" the course's own map
// description specifies for the start area. See PLAN.md for the full
// derivation.
types::MapConfig buildHiddenMapConfig(const types::SimulationConfigData& simulation,
                                       const NpyArray::shape_t& shape) {
    const double res = simulation.map_resolution.force_numerical_value_in(cm);

    return types::MapConfig{
        types::MappingBounds{
            0.0 * x_extent[cm],
            static_cast<double>(shape[0]) * res * x_extent[cm],
            0.0 * y_extent[cm],
            static_cast<double>(shape[1]) * res * y_extent[cm],
            0.0 * z_extent[cm],
            static_cast<double>(shape[2]) * res * z_extent[cm],
        },
        Position3D{},
        simulation.map_resolution,
    };
}

// How many times finer than the truth map's own resolution a request is
// allowed to go - a chosen bound, not a derived one: large enough to be
// generous for real use, small enough to keep voxel count from growing
// unbounded on top of the separate MAX_OUTPUT_VOXELS cap below.
constexpr double kMaxFinerFactor = 32.0;

// Decides the output map's actual resolution. Two firm rules, both stricter
// than "accept anything >= truth resolution":
//
// 1. Never accept a resolution coarser than the truth map's own. Unlike a
// finer request (which only subdivides an already-uniform truth region into
// more cells sharing the same ground truth - no information is gained, but
// none is lost either), a coarser request actively discards real, known
// detail: one output cell can span multiple truth cells with genuinely
// different Occupied/Empty ground truth, and whichever a scan happens to
// sample first "wins" for the whole coarse cell, silently misrepresenting
// the rest.
//
// 2. Only accept a finer resolution if it evenly divides the truth
// resolution (an exact integer subdivision) and the resulting ratio is at
// most kMaxFinerFactor.
//
// KNOWN LIMITATION (see algorithm.md's investigation): accepting a finer
// resolution can make MappingAlgorithmImpl's belief-safety check
// (nearestUnsafeCell treats any non-Empty voxel, including Unmapped, as an
// obstacle) falsely conclude an area is fully explored when the lidar's
// fixed beam count from a single scan vantage hasn't closed every Unmapped
// gap yet - this was measured to make drone radius irrelevant to the
// outcome in several official scenarios even after widening the scan
// direction density (buildScanDirections). Investigation ongoing; this
// policy still accepts clean finer subdivisions because rejecting them
// outright loses real capability for scenarios that don't hit the bug, and
// the resolution-status reporting (Accepted/Ignored/IgnoredTooSmall) already
// makes it visible when a request wasn't honored.
//
// Anything that fails either rule falls back to the truth resolution
// outright (IgnoredTooSmall/Ignored, per SimulationRunImpl::inferResolutionStatus,
// which independently re-derives the reported status from whatever
// resolution this function actually picks).
PhysicalLength computeOutputResolution(const types::MissionConfigData& mission,
                                        PhysicalLength truth_resolution) {
    constexpr double kEpsilon = 1e-9;
    const double requested = mission.gps_resolution.force_numerical_value_in(cm)
                           * mission.output_mapping_resolution_factor;
    const double truth = truth_resolution.force_numerical_value_in(cm);

    if (requested <= 0.0 || requested >= truth - kEpsilon) {
        // Coarser (or invalid/non-positive) requests are always denied; an
        // exact match to truth resolution "survives" this trivially, since
        // falling back to truth resolution is a no-op for that case.
        return truth_resolution;
    }

    const double ratio = truth / requested;
    const double rounded_ratio = std::round(ratio);
    if (std::abs(ratio - rounded_ratio) > kEpsilon || rounded_ratio > kMaxFinerFactor) {
        return truth_resolution;
    }
    return requested * cm;
}

// Whether a drone of the given radius, resting (not swept along any path)
// at `pos`, overlaps any Occupied/OutOfBounds voxel of `map`. Deliberately
// uses the drone's true radius alone, with no sampling-driven padding: that
// padding (see MockMovement's own computeSweepSampling) exists solely to
// compensate for approximating a *continuous sweep* with discrete samples,
// which doesn't apply here - the drone simply spawns at rest at `pos`, it
// never sweeps to get there. Reusing MockMovement's padded, swept-path
// formula for this one-time spawn check would reject configurations that
// are physically fine - exactly what surfaced against this project's own
// official 24-scenario composition (drone_large fit safely at its declared
// spawn point with 10cm of real clearance - more than its own 7.5cm radius
// - but not the swept check_r's inflated 12.5cm). A small, purpose-built
// check kept local to this one caller, rather than growing MockMovement's
// public API for a concern that isn't actually about movement.
bool isRestingPositionSafe(const IMap3D& map, const Position3D& pos, PhysicalLength radius) {
    const auto config = map.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double check_r = radius.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    const double px = pos.x.force_numerical_value_in(cm);
    const double py = pos.y.force_numerical_value_in(cm);
    const double pz = pos.z.force_numerical_value_in(cm);

    const auto steps = static_cast<long>(std::ceil(check_r / res_cm)) + 1;
    const auto cix = static_cast<long>(std::floor((px - ox) / res_cm));
    const auto ciy = static_cast<long>(std::floor((py - oy) / res_cm));
    const auto ciz = static_cast<long>(std::floor((pz - oz) / res_cm));
    const double check_r_sq = check_r * check_r;

    for (long dx = -steps; dx <= steps; ++dx) {
        for (long dy = -steps; dy <= steps; ++dy) {
            for (long dz = -steps; dz <= steps; ++dz) {
                const double x_min = ox + static_cast<double>(cix + dx) * res_cm;
                const double y_min = oy + static_cast<double>(ciy + dy) * res_cm;
                const double z_min = oz + static_cast<double>(ciz + dz) * res_cm;
                const double x_max = x_min + res_cm;
                const double y_max = y_min + res_cm;
                const double z_max = z_min + res_cm;

                const Position3D cell_center{
                    ((x_min + x_max) * 0.5) * x_extent[cm],
                    ((y_min + y_max) * 0.5) * y_extent[cm],
                    ((z_min + z_max) * 0.5) * z_extent[cm],
                };
                const auto voxel = map.atVoxel(cell_center);
                if (voxel != types::VoxelOccupancy::Occupied && voxel != types::VoxelOccupancy::OutOfBounds) {
                    continue;
                }

                const double clamped_x = std::min(std::max(px, x_min), x_max);
                const double clamped_y = std::min(std::max(py, y_min), y_max);
                const double clamped_z = std::min(std::max(pz, z_min), z_max);
                const double dist_sq = (px - clamped_x) * (px - clamped_x)
                    + (py - clamped_y) * (py - clamped_y) + (pz - clamped_z) * (pz - clamped_z);
                if (dist_sq < check_r_sq) {
                    return false;
                }
            }
        }
    }
    return true;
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

    // Reject a simulation whose configured initial_drone_position already
    // collides with the hidden (ground-truth) map before a mission ever
    // starts, rather than letting it surface later as a confusing "advance
    // failed: hit occupied voxel at (my own current position)" the first
    // time the drone tries to move - or, worse, going entirely undetected
    // if the mapping algorithm's first few commands happen to be scans
    // (which never touch MockMovement at all). "DRONE_HITS_OBSTACLE" matches
    // the error code the assignment's own example score report uses for
    // exactly this situation.
    if (!isRestingPositionSafe(*hidden_map, simulation.initial_drone_position, drone.radius)) {
        throw std::runtime_error(
            "DRONE_HITS_OBSTACLE: initial drone position ("
            + std::to_string(simulation.initial_drone_position.x.force_numerical_value_in(cm)) + ", "
            + std::to_string(simulation.initial_drone_position.y.force_numerical_value_in(cm)) + ", "
            + std::to_string(simulation.initial_drone_position.z.force_numerical_value_in(cm))
            + ") collides with the hidden map");
    }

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
