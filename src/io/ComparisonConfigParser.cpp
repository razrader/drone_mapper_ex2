#include <drone_mapper/io/ComparisonConfigParser.h>

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

namespace drone_mapper::io {

namespace {

types::MappingBounds parseBoundaries(const YAML::Node& node) {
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

ComparisonMapSpec parseMapSpec(const YAML::Node& node) {
    ComparisonMapSpec spec;
    if (node["map_res_cm"]) {
        spec.resolution = node["map_res_cm"].as<double>() * cm;
    }
    if (const auto& offset = node["map_offset"]) {
        spec.offset = Position3D{
            offset["x_offset"].as<double>(0.0) * x_extent[cm],
            offset["y_offset"].as<double>(0.0) * y_extent[cm],
            offset["height_offset"].as<double>(0.0) * z_extent[cm],
        };
    }
    if (const auto& boundaries = node["map_boundaries"]) {
        spec.boundaries = parseBoundaries(boundaries);
    }
    return spec;
}

} // namespace

ComparisonConfig parseComparisonConfig(const std::filesystem::path& path) {
    const YAML::Node root = YAML::LoadFile(path.string());
    // Accept either a bare {original:, target:} document or one nested one
    // level deeper under a `comparison_config:` key, matching how every
    // other top-level config file in this codebase names its own root key
    // (simulation_config:, mission_config:, ...) - see the assignment doc's
    // own worked example, which shows comparison_config: as the root key.
    const YAML::Node& root_or_nested = root["comparison_config"] ? root["comparison_config"] : root;

    ComparisonConfig config;
    if (const auto& original = root_or_nested["original"]) {
        config.original = parseMapSpec(original);
    }
    if (const auto& target = root_or_nested["target"]) {
        config.target = parseMapSpec(target);
    }

    const double original_res_cm = config.original.resolution.force_numerical_value_in(cm);
    const double target_res_cm = config.target.resolution.force_numerical_value_in(cm);
    if (std::abs(original_res_cm - target_res_cm) > 1e-9) {
        throw std::runtime_error(
            "comparison_config: original/target resolutions must match (differing resolutions "
            "is an optional bonus feature, not supported here): " + std::to_string(original_res_cm)
            + "cm vs " + std::to_string(target_res_cm) + "cm");
    }

    return config;
}

} // namespace drone_mapper::io
