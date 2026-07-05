#pragma once

#include <drone_mapper/types/MapTypes.h>

#include <yaml-cpp/yaml.h>

namespace drone_mapper::io {

// Shared by YamlParser (mission boundaries) and ComparisonConfigParser
// (map_boundaries) - both YAML shapes are identical
// (x_boundary/y_boundary/height_boundary, each with min_cm/max_cm), so this
// is one parser for one shape, not two tools sharing state or config
// concerns.
inline types::MappingBounds parseBoundaries(const YAML::Node& node) {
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

} // namespace drone_mapper::io
