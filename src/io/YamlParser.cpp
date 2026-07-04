#include <drone_mapper/io/YamlParser.h>

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace drone_mapper::io {

// Resolves a path relative to a base directory. Absolute paths pass through unchanged.
static std::filesystem::path resolve(const std::filesystem::path& base_dir,
                                      const std::string& raw) {
    std::filesystem::path p{raw};
    if (p.is_absolute()) { return p; }
    return base_dir / p;
}

// Parses x/y/height boundary nodes into MappingBounds.
static types::MappingBounds parseBoundaries(const YAML::Node& node) {
    const auto& xb = node["x_boundary"];
    const auto& yb = node["y_boundary"];
    const auto& hb = node["height_boundary"];
    return types::MappingBounds{
        xb["min_cm"].as<double>() * x_extent[cm],
        xb["max_cm"].as<double>() * x_extent[cm],
        yb["min_cm"].as<double>() * y_extent[cm],
        yb["max_cm"].as<double>() * y_extent[cm],
        hb["min_cm"].as<double>() * z_extent[cm],
        hb["max_cm"].as<double>() * z_extent[cm],
    };
}

// ============================================================================
// map_axes_offset semantics — READ THIS BEFORE TOUCHING offset-related code.
//
// `map_axes_offset` places the hidden map's *local* origin (0,0,0) at a given
// *world* coordinate (see the assignment doc's own comment on the field:
// "Turns (0,0,0)-> (x_offset,y_offset,height_offset)"). SimulationConfigData's
// map_offset already gets threaded into buildHiddenMapConfig()
// (SimulationRunFactoryImpl.cpp) so the hidden map itself is built directly
// in this offset world frame - that part was already correct.
//
// The bug this section fixes: `initial_drone_position` (parsed here) and each
// mission's `boundaries` (parsed by loadMissionConfig, combined with a
// specific simulation's offset in loadComposition below) were being treated
// as *independent* absolute-world coordinates, with map_offset never applied
// to either. Whenever a simulation's offset is (0,0,0) this is invisible
// (offset+x == x) - which is why it went unnoticed by every fixture built
// earlier in this project (test_configs/, the room scratch fixtures) - but
// for any simulation with a nonzero offset, the drone would start, and the
// mission would explore, in completely the wrong region relative to where
// the hidden map's actual content was placed.
//
// Found while investigating why `inputs/simulation/house_simulation.yaml`
// (map_axes_offset.height_offset: 150) scored 0 against the course-provided
// benchmark map: the mission's own height_boundary (e.g. [0,60]) never
// overlaps the hidden map's real world Z-range ([150,460], derived from
// buildHiddenMapConfig = offset + [0, shape_z*resolution]), so every query
// the drone could possibly make landed OutOfBounds against the hidden map -
// nothing was ever resolved to Empty/Occupied. Direct voxel-layer inspection
// of the map confirmed the actual house structure (solid ground, two floors,
// roof) sits entirely within that [150,460] world range, matching the
// assignment's own textual description of the map's floor heights.
//
// Confirming evidence this is the intended semantics, not just a fixture
// authoring mistake: the assignment spec's own "Single Simulation" example
// has the *exact same pattern* - initial_drone_position.height_cm: 150
// alongside map_axes_offset.height_offset: 1500. Read as independent
// absolute coordinates, the example's own drone would start 1350cm below
// where its own map is placed - the same nonsensical mismatch. The only
// reading under which the assignment's own example makes sense is:
// initial_drone_position and mission boundaries are meant to be relative to
// map_axes_offset, i.e. `world_position = local_position + map_axes_offset`.
//
// See PLAN.md's "map_axes_offset semantics" entry and CLAUDE.md for the same
// writeup kept in sync, so this reasoning survives independently of this
// comment.
// ============================================================================

// Adds a world-space offset to a local position, per the semantics above.
static Position3D applyOffset(const Position3D& local, const Position3D& offset) {
    return Position3D{
        local.x + offset.x,
        local.y + offset.y,
        local.z + offset.z,
    };
}

// Shifts a MappingBounds by a world-space offset, per the semantics above -
// used to place a mission's boundaries into the same world frame as the
// simulation (and hidden map) they're being run against.
static types::MappingBounds applyOffset(const types::MappingBounds& bounds, const Position3D& offset) {
    return types::MappingBounds{
        bounds.min_x + offset.x,
        bounds.max_x + offset.x,
        bounds.min_y + offset.y,
        bounds.max_y + offset.y,
        bounds.min_height + offset.z,
        bounds.max_height + offset.z,
    };
}

// Parses simulation config. map_axes_offset location: UNCONFIRMED ASSUMPTION,
// see the "map_axes_offset semantics" comment above parseBoundaries. The
// assignment doc's own example shows map_axes_offset as a YAML sibling of
// simulation_config (root level), but that doc has at least one demonstrably
// broken indentation example elsewhere (a height_boundary field rendered at
// column 0, structurally disconnected from its parent) - so its indentation
// isn't trustworthy evidence either way. Chosen for now: nested inside
// simulation_config, matching how the course-provided inputs/ fixture files
// (house_simulation.yaml etc.) actually wrote it - our best guess is that
// those reflect the real intended format, pending a course forum answer. If
// that answer contradicts this, swap `sc["map_axes_offset"]` back to
// `root["map_axes_offset"]` here - nothing else in this function depends on
// which one is correct.
types::SimulationConfigData YamlParser::loadSimulationConfig(const std::filesystem::path& path) {
    return loadSimulationConfig(path, path.parent_path());
}

// map_filename resolves relative to base_dir - the *top-level composition
// file's* directory when called from loadComposition (see PLAN.md's
// "map_filename path resolution" entry), or the config file's own directory
// when called standalone via the single-argument overload above.
types::SimulationConfigData YamlParser::loadSimulationConfig(const std::filesystem::path& path,
                                                              const std::filesystem::path& base_dir) {
    const YAML::Node root = YAML::LoadFile(path.string());
    const auto& sc = root["simulation_config"];
    if (!sc) {
        throw std::runtime_error("Missing 'simulation_config' in " + path.string());
    }

    const auto& pos = sc["initial_drone_position"];
    const auto& offset = sc["map_axes_offset"];

    Position3D map_offset{};
    if (offset) {
        map_offset = Position3D{
            offset["x_offset"].as<double>() * x_extent[cm],
            offset["y_offset"].as<double>() * y_extent[cm],
            offset["height_offset"].as<double>() * z_extent[cm],
        };
    }

    auto map_path = resolve(base_dir, sc["map_filename"].as<std::string>());

    // initial_drone_position is written in the map's *local* frame and must
    // be placed into the world frame via map_axes_offset before use -
    // see the "map_axes_offset semantics" comment above parseBoundaries.
    const Position3D local_position{
        pos["x_cm"].as<double>() * x_extent[cm],
        pos["y_cm"].as<double>() * y_extent[cm],
        pos["height_cm"].as<double>() * z_extent[cm],
    };

    return types::SimulationConfigData{
        map_path,
        sc["map_resolution_cm"].as<double>() * cm,
        map_offset,
        applyOffset(local_position, map_offset),
        sc["initial_angle_deg"].as<double>() * horizontal_angle[deg],
    };
}

// Parses mission config; output_mapping_resolution_factor defaults to 1 if absent.
types::MissionConfigData YamlParser::loadMissionConfig(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    const auto& mc = root["mission_config"];
    if (!mc) {
        throw std::runtime_error("Missing 'mission_config' in " + path.string());
    }

    double factor = 1.0;
    if (mc["output_mapping_resolution_factor"]) {
        factor = mc["output_mapping_resolution_factor"].as<double>();
    }

    return types::MissionConfigData{
        mc["max_steps"].as<std::size_t>(),
        mc["gps_resolution_cm"].as<double>() * cm,
        factor,
        parseBoundaries(mc["boundaries"]),
    };
}

types::DroneConfigData YamlParser::loadDroneConfig(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    const auto& dc = root["drone_config"];
    if (!dc) {
        throw std::runtime_error("Missing 'drone_config' in " + path.string());
    }

    // dimensions_cm is diameter; DroneConfigData::radius is half of that.
    return types::DroneConfigData{
        (dc["dimensions_cm"].as<double>() / 2.0) * cm,
        dc["max_rotate_deg"].as<double>() * horizontal_angle[deg],
        dc["max_advance_cm"].as<double>() * cm,
        dc["max_elevate_cm"].as<double>() * cm,
    };
}

// Parses lidar config: z_min, z_max, d spacing, and number of FOV circles.
types::LidarConfigData YamlParser::loadLidarConfig(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    const auto& lc = root["lidar_config"];
    if (!lc) {
        throw std::runtime_error("Missing 'lidar_config' in " + path.string());
    }

    return types::LidarConfigData{
        lc["z_min_cm"].as<double>() * cm,
        lc["z_max_cm"].as<double>() * cm,
        lc["d_cm"].as<double>() * cm,
        lc["fov_circles"].as<std::size_t>(),
    };
}

// Loads the top-level composition file and recursively loads all referenced configs.
types::SimulationCompositionData YamlParser::loadComposition(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    const auto& sc = root["simulation_compositions"];
    if (!sc) {
        throw std::runtime_error("Missing 'simulation_compositions' in " + path.string());
    }

    const auto base_dir = path.parent_path();

    // Parse simulation groups (each simulation paired with its missions).
    std::vector<std::tuple<types::SimulationConfigData, std::vector<types::MissionConfigData>>>
        sim_mission_groups;
    for (const auto& sim_node : sc["simulations"]) {
        auto sim_path = resolve(base_dir, sim_node["simulation_config"].as<std::string>());
        auto sim_config = loadSimulationConfig(sim_path, base_dir);

        std::vector<types::MissionConfigData> missions;
        for (const auto& mission_node : sim_node["mission_configs"]) {
            auto mission_path = resolve(base_dir, mission_node.as<std::string>());
            auto mission_config = loadMissionConfig(mission_path);

            // Mission boundaries are written in the map's *local* frame, same
            // as initial_drone_position above - place them into this
            // simulation's world frame via its map_axes_offset before use.
            // Applied here (per simulation-mission pairing), not inside
            // loadMissionConfig itself, because a single mission YAML file
            // could in principle be listed under multiple simulations with
            // different offsets in the same composition - each pairing gets
            // its own freshly-loaded, freshly-offset MissionConfigData.
            // See the "map_axes_offset semantics" comment above
            // parseBoundaries for the full reasoning.
            mission_config.mission_bounds = applyOffset(mission_config.mission_bounds, sim_config.map_offset);

            missions.push_back(std::move(mission_config));
        }
        sim_mission_groups.emplace_back(std::move(sim_config), std::move(missions));
    }

    // Parse drone configs.
    std::vector<types::DroneConfigData> drones;
    for (const auto& drone_node : sc["drone_configs"]) {
        auto drone_path = resolve(base_dir, drone_node.as<std::string>());
        drones.push_back(loadDroneConfig(drone_path));
    }

    // Parse lidar configs.
    std::vector<types::LidarConfigData> lidars;
    for (const auto& lidar_node : sc["lidar_configs"]) {
        auto lidar_path = resolve(base_dir, lidar_node.as<std::string>());
        lidars.push_back(loadLidarConfig(lidar_path));
    }

    return types::SimulationCompositionData{
        path,
        std::move(sim_mission_groups),
        std::move(drones),
        std::move(lidars),
    };
}

} // namespace drone_mapper::io
