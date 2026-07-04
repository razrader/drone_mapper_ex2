#pragma once

#include <drone_mapper/Types.h>
#include <drone_mapper/types/MapTypes.h>

#include <filesystem>
#include <optional>

namespace drone_mapper::io {

// One map's worth of settings out of a comparison_config YAML file - see
// ComparisonConfig below. Mirrors the assignment's own worked example
// ("Maps Comparison" section): map_res_cm / map_offset / map_boundaries,
// all optional. Any field left unset by the YAML keeps its documented
// default here (resolution 1cm, zero offset, boundaries derived from the
// map's own .npy shape once loaded - the caller fills that part in, since
// this parser has no access to the loaded map).
struct ComparisonMapSpec {
    PhysicalLength resolution = 1.0 * cm;
    Position3D offset{};
    std::optional<types::MappingBounds> boundaries{};
};

// Parsed result of a comparison_config=<path> YAML file, matching the
// assignment doc's nested `comparison_config: {original: {...}, target:
// {...}}` schema - see maps_comparison_main.cpp's own header comment for why
// the previous flat resolution_cm/offset schema was wrong (it couldn't
// express the spec's own worked example, which gives original/target
// different, non-zero offsets).
struct ComparisonConfig {
    ComparisonMapSpec original{};
    ComparisonMapSpec target{};
};

// Parses a comparison_config YAML file at `path`. Throws std::runtime_error
// (via yaml-cpp) if the file can't be read/parsed, or if the resolutions
// given for original/target differ (differing *resolutions* between the two
// maps is explicitly called out as an optional bonus feature in the
// assignment doc, not supported here - differing *offsets*, which the spec's
// own worked example requires, are always supported).
[[nodiscard]] ComparisonConfig parseComparisonConfig(const std::filesystem::path& path);

} // namespace drone_mapper::io
