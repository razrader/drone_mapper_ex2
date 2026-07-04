#pragma once

#include <drone_mapper/types/DroneTypes.h>
#include <drone_mapper/types/LidarTypes.h>
#include <drone_mapper/types/MapTypes.h>
#include <drone_mapper/types/MissionTypes.h>
#include <drone_mapper/types/SimulationTypes.h>

#include <filesystem>

namespace drone_mapper::io {

class YamlParser {
public:
    static types::SimulationCompositionData loadComposition(const std::filesystem::path& path);
    static types::SimulationConfigData loadSimulationConfig(const std::filesystem::path& path);
    // Same as above, but resolves map_filename relative to base_dir instead
    // of path.parent_path() - used internally by loadComposition, where
    // nested references (map_filename inside a simulation_config file listed
    // by a top-level composition) are meant to resolve relative to the
    // composition file's own directory, not the referencing file's directory.
    // See PLAN.md's "map_filename path resolution" entry for the full
    // reasoning (confirmed against the official course skeleton's own
    // inputs/ fixtures, which only make sense under this convention).
    static types::SimulationConfigData loadSimulationConfig(const std::filesystem::path& path,
                                                             const std::filesystem::path& base_dir);
    static types::MissionConfigData loadMissionConfig(const std::filesystem::path& path);
    static types::DroneConfigData loadDroneConfig(const std::filesystem::path& path);
    static types::LidarConfigData loadLidarConfig(const std::filesystem::path& path);
};

} // namespace drone_mapper::io
