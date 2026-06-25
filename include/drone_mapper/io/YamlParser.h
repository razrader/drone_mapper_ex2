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
    static types::MissionConfigData loadMissionConfig(const std::filesystem::path& path);
    static types::DroneConfigData loadDroneConfig(const std::filesystem::path& path);
    static types::LidarConfigData loadLidarConfig(const std::filesystem::path& path);
};

} // namespace drone_mapper::io
