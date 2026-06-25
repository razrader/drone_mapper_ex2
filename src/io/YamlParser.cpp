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

// Parses simulation config; map_axes_offset is at root level per assignment spec.
types::SimulationConfigData YamlParser::loadSimulationConfig(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    const auto& sc = root["simulation_config"];
    if (!sc) {
        throw std::runtime_error("Missing 'simulation_config' in " + path.string());
    }

    const auto& pos = sc["initial_drone_position"];
    const auto& offset = root["map_axes_offset"];

    Position3D map_offset{};
    if (offset) {
        map_offset = Position3D{
            offset["x_offset"].as<double>() * x_extent[cm],
            offset["y_offset"].as<double>() * y_extent[cm],
            offset["height_offset"].as<double>() * z_extent[cm],
        };
    }

    // map_filename is relative to the config file's directory.
    auto base_dir = path.parent_path();
    auto map_path = resolve(base_dir, sc["map_filename"].as<std::string>());

    return types::SimulationConfigData{
        map_path,
        sc["map_resolution_cm"].as<double>() * cm,
        map_offset,
        Position3D{
            pos["x_cm"].as<double>() * x_extent[cm],
            pos["y_cm"].as<double>() * y_extent[cm],
            pos["height_cm"].as<double>() * z_extent[cm],
        },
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
        auto sim_config = loadSimulationConfig(sim_path);

        std::vector<types::MissionConfigData> missions;
        for (const auto& mission_node : sim_node["mission_configs"]) {
            auto mission_path = resolve(base_dir, mission_node.as<std::string>());
            missions.push_back(loadMissionConfig(mission_path));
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
