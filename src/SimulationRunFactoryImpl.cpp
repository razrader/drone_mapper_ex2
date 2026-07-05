#include <drone_mapper/SimulationRunFactoryImpl.h>

#include <drone_mapper/CollisionSampling.h>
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
    // shape[0..2] below is undefined behavior for anything but a 3D array -
    // Map3DImpl::atVoxel/set defensively check shape.size() < 3 themselves,
    // but that check never gets a chance to run if this function has already
    // indexed past the vector's end while building the config it needs.
    if (shape.size() < 3) {
        throw std::runtime_error("INVALID_CONFIG: hidden map '" + simulation.map_filename.string()
            + "' is not a 3D array (shape has " + std::to_string(shape.size()) + " dimensions)");
    }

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

// Decides the output map's actual resolution. Two firm rules, stricter than
// "accept anything >= truth resolution":
//
// 1. Never accept a resolution coarser than the truth map's own - a coarser
// request actively discards real, known detail (one output cell could span
// multiple truth cells with genuinely different ground truth, and whichever
// a scan samples first silently wins for the whole cell). A finer request
// only subdivides an already-uniform region - no information gained or lost.
//
// 2. Only accept a finer resolution if it evenly divides the truth
// resolution (an exact integer subdivision) within kMaxFinerFactor.
//
// Anything that fails either rule falls back to the truth resolution
// (IgnoredTooSmall/Ignored, per SimulationRunImpl::inferResolutionStatus,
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

                const Position3D cell_center = aabbCenterCm(x_min, x_max, y_min, y_max, z_min, z_max);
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

// Rejects any config value that is negative - not just zero, which is a
// legal (if useless) "disabled" state for several of these fields (e.g.
// max_steps==0 already runs zero mission steps without error; a drone with
// max_advance==0 simply never advances). A negative value has no physical
// meaning for any of these fields (a distance, an angle limit, or a
// resolution factor can't be negative) and would otherwise silently corrupt
// every downstream geometry formula that assumes a non-negative magnitude
// (e.g. computeSweepSampling's check_r, or a negative resolution factor
// producing a negative "requested" resolution in computeOutputResolution).
void validateNoNegativeConfigValues(const types::MissionConfigData& mission,
                                    const types::DroneConfigData& drone,
                                    const types::LidarConfigData& lidar) {
    const auto reject = [](bool is_negative, const char* field) {
        if (is_negative) {
            throw std::runtime_error(std::string("INVALID_CONFIG: ") + field + " must not be negative");
        }
    };
    reject(drone.radius.force_numerical_value_in(cm) < 0.0, "drone radius");
    reject(drone.max_rotate.force_numerical_value_in(deg) < 0.0, "drone max_rotate");
    reject(drone.max_advance.force_numerical_value_in(cm) < 0.0, "drone max_advance");
    reject(drone.max_elevate.force_numerical_value_in(cm) < 0.0, "drone max_elevate");
    reject(lidar.z_min.force_numerical_value_in(cm) < 0.0, "lidar z_min");
    reject(lidar.z_max.force_numerical_value_in(cm) < 0.0, "lidar z_max");
    reject(lidar.d.force_numerical_value_in(cm) < 0.0, "lidar d");
    reject(mission.gps_resolution.force_numerical_value_in(cm) < 0.0, "mission gps_resolution");
    reject(mission.output_mapping_resolution_factor < 0.0, "mission output_mapping_resolution_factor");
}

// Unlike the fields in validateNoNegativeConfigValues (where zero is a
// legal, merely-useless "disabled" state), map_resolution has no such safe
// zero case: Map3DImpl::worldToVoxel divides world coordinates by it
// directly, so zero produces NaN/Inf voxel indices and a negative value
// inverts every voxel lookup - both silently, since neither the division nor
// the resulting garbage index throws on its own. Checked separately from
// (and more strictly than) validateNoNegativeConfigValues, since this one
// field must reject <= 0, not just < 0.
void validateMapResolution(const types::SimulationConfigData& simulation) {
    if (simulation.map_resolution.force_numerical_value_in(cm) <= 0.0) {
        throw std::runtime_error("INVALID_CONFIG: simulation map_resolution must be greater than zero");
    }
}

// Rejects structurally inverted ranges - not extreme values, but ones where
// the "min" side is actually past the "max" side. Individually-non-negative
// fields can still be inverted (e.g. z_min=100cm, z_max=20cm), and unlike a
// merely unusual value, an inverted range corrupts *other* fields' meaning
// rather than just itself: MockLidar::traceBeam only ever samples up to
// z_max, so z_min > z_max makes every real hit within range get reported as
// distance 0 (the "too close to measure" signal) instead of its real
// distance, and ScanResultToVoxels then marks the near segment
// PotentiallyOccupied out to z_min - *farther* than the beam ever actually
// swept. A mission's inverted per-axis bounds would similarly corrupt the
// mission-bounds/hidden-map overlap check below, which assumes min <= max on
// both boxes.
void validateNoInvertedRanges(const types::MissionConfigData& mission, const types::LidarConfigData& lidar) {
    if (lidar.z_min > lidar.z_max) {
        throw std::runtime_error("INVALID_CONFIG: lidar z_min must not be greater than z_max");
    }
    const auto& b = mission.mission_bounds;
    if (b.min_x > b.max_x || b.min_y > b.max_y || b.min_height > b.max_height) {
        throw std::runtime_error("INVALID_CONFIG: mission bounds min must not be greater than max on any axis");
    }
}

// True if the two AABBs share any positive-volume intersection - edges that
// merely touch (a's max exactly equal to b's min) don't count, since that's
// a zero-width sliver, not a real overlap.
bool boundsOverlap(const types::MappingBounds& a, const types::MappingBounds& b) {
    return a.min_x < b.max_x && a.max_x > b.min_x
        && a.min_y < b.max_y && a.max_y > b.min_y
        && a.min_height < b.max_height && a.max_height > b.min_height;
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
    validateNoNegativeConfigValues(mission, drone, lidar);
    validateNoInvertedRanges(mission, lidar);
    validateMapResolution(simulation);

    // Load hidden (truth) map from .npy file.
    auto hidden_npy = std::make_shared<NpyArray>();
    auto err = hidden_npy->LoadNPY(simulation.map_filename.string());
    if (err) {
        throw std::runtime_error("Failed to load hidden map '"
            + simulation.map_filename.string() + "': " + err);
    }
    const auto hidden_config = buildHiddenMapConfig(simulation, hidden_npy->Shape());
    auto hidden_map = std::make_unique<Map3DImpl>(std::move(hidden_npy), hidden_config);

    // Reject a mission whose declared operating volume doesn't even overlap
    // the hidden map it's supposed to explore - every mission-boundary check
    // downstream (isInBounds, classifyBlockerNear's OutOfBounds-as-blocker
    // treatment) would otherwise silently make the *entire* mission
    // unreachable, reporting a confusing "boxed in, Finished" instead of the
    // real problem: the mission and the map don't share any physical space.
    if (!boundsOverlap(mission.mission_bounds, hidden_config.boundaries)) {
        throw std::runtime_error("MISSION_BOUNDS_OUTSIDE_MAP: mission bounds do not overlap the hidden map's extent");
    }

    // Reject a spawn position that isn't even on the hidden map at all,
    // before the collision check below - a spawn entirely off-map would
    // otherwise be reported as "collides with the hidden map" (technically
    // true, since isRestingPositionSafe treats OutOfBounds as unsafe too,
    // but a misleading message for what's actually a spawn-outside-the-map
    // misconfiguration).
    if (!hidden_map->isInBounds(simulation.initial_drone_position)) {
        throw std::runtime_error(
            "DRONE_SPAWN_OUTSIDE_MAP: initial drone position ("
            + std::to_string(simulation.initial_drone_position.x.force_numerical_value_in(cm)) + ", "
            + std::to_string(simulation.initial_drone_position.y.force_numerical_value_in(cm)) + ", "
            + std::to_string(simulation.initial_drone_position.z.force_numerical_value_in(cm))
            + ") is outside the hidden map's bounds");
    }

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
    auto movement = std::make_unique<MockMovement>(*gps, *hidden_map, drone, output_resolution);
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
