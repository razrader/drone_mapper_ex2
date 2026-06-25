#pragma once

#include <drone_mapper/types/SimulationTypes.h>

#include <filesystem>

namespace drone_mapper::io {

class YamlReportWriter {
public:
    static void write(const types::SimulationManagerReport& report,
                      const std::filesystem::path& output_file);
};

} // namespace drone_mapper::io
