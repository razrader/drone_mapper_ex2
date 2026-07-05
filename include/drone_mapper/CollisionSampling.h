#pragma once

#include <drone_mapper/Units.h>
#include <drone_mapper/types/MapTypes.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace drone_mapper {

// Shared by MockMovement and MappingAlgorithmImpl - both are independent
// safety authorities that must never depend on each other, but this formula
// is pure geometry with no map/state dependency, so sharing it doesn't
// couple them: it just keeps the touching-coverage math itself from
// silently drifting between two copies.
struct SweepSampling {
    double check_r_cm;
    int samples_per_resolution;
};

// Below this, a radius is treated as zero for sampling-density purposes -
// resolution / (2 * radius) would otherwise blow up for a literal zero.
constexpr double kNegligibleRadiusCm = 1e-9;

// Caps sampling density for a near-zero-radius drone, where the density
// formula below would otherwise call for arbitrarily many samples.
constexpr int kMaxSamplesPerResolution = 20;

// The padding added to a drone's radius when sampling discretely is half the
// sample spacing (see computeSweepSampling's derivation) - this is where
// that half comes from, not an arbitrary tuning knob.
constexpr double kSampleSpacingPaddingFactor = 0.5;

// A drone's own radius bounds how many samples-per-resolution-cm are needed
// to keep the sampling-driven padding (spacing * kSampleSpacingPaddingFactor)
// from dominating check_r. checkCollision-style callers don't test a move
// continuously, they sample at discrete points; the padding compensates so
// no real obstacle between two samples spaced `d` apart can be missed (each
// sample checked with radius `r + d/2` catches anything within d/2 of either
// sample, by the triangle inequality). This picks a smaller `d` (denser
// sampling) when the drone is small relative to resolution, capping the
// padding at roughly the drone's own radius instead of always paying a flat
// resolution/2.
inline SweepSampling computeSweepSampling(double radius_cm, double resolution_cm) {
    int samples_per_resolution = kMaxSamplesPerResolution;
    if (radius_cm > kNegligibleRadiusCm) {
        samples_per_resolution = std::clamp(
            static_cast<int>(std::ceil(resolution_cm / (2.0 * radius_cm))), 1, kMaxSamplesPerResolution);
    }
    const double spacing_cm = resolution_cm / static_cast<double>(samples_per_resolution);
    return SweepSampling{radius_cm + spacing_cm * kSampleSpacingPaddingFactor, samples_per_resolution};
}

// The exact geometric center of an axis-aligned box given in cm - shared by
// every sphere-vs-AABB safety scan (MockMovement::checkPointCollision,
// MappingAlgorithmImpl::classifyBlockerNear/markCurrentPositionBodySafe,
// SimulationRunFactoryImpl::isRestingPositionSafe), which all need a cell's
// center to query IMap3D::atVoxel. Pure geometry, no map/state dependency -
// sharing it doesn't couple those independent safety authorities together,
// same reasoning as computeSweepSampling above.
constexpr double kMidpointFactor = 0.5;

inline Position3D aabbCenterCm(double x_min, double x_max, double y_min, double y_max, double z_min,
                               double z_max) {
    return Position3D{
        ((x_min + x_max) * kMidpointFactor) * x_extent[cm],
        ((y_min + y_max) * kMidpointFactor) * y_extent[cm],
        ((z_min + z_max) * kMidpointFactor) * z_extent[cm],
    };
}

// Offset from a grid cell's corner index to its center - half a cell on
// every axis.
constexpr double kCellCenterOffset = 0.5;

// Shared grid<->world conversion for a map with the given config - used by
// both MockMovement (against the hidden map) and MappingAlgorithmImpl
// (against the belief/output map). Each still calls these against its own
// map's own config, so this doesn't share any map state between the two,
// only the pure index-arithmetic formula.
inline std::array<long, 3> gridCellIndex(const types::MapConfig& config, const Position3D& pos) {
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    return {
        static_cast<long>(std::floor((pos.x.force_numerical_value_in(cm) - ox) / res_cm)),
        static_cast<long>(std::floor((pos.y.force_numerical_value_in(cm) - oy) / res_cm)),
        static_cast<long>(std::floor((pos.z.force_numerical_value_in(cm) - oz) / res_cm)),
    };
}

inline Position3D gridCellCenter(const types::MapConfig& config, const std::array<long, 3>& index) {
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    return Position3D{
        (ox + (static_cast<double>(index[0]) + kCellCenterOffset) * res_cm) * x_extent[cm],
        (oy + (static_cast<double>(index[1]) + kCellCenterOffset) * res_cm) * y_extent[cm],
        (oz + (static_cast<double>(index[2]) + kCellCenterOffset) * res_cm) * z_extent[cm],
    };
}

} // namespace drone_mapper
