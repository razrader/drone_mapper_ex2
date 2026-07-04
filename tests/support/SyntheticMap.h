#pragma once

#include <drone_mapper/Map3DImpl.h>

#include <cstddef>
#include <memory>

namespace drone_mapper::test_support {

// Builds an owned, uniformly-filled synthetic Map3DImpl for use as a hidden
// ground-truth map or an output map in component tests. Every voxel starts
// as `fill`; callers mutate individual voxels afterward via Map3DImpl::set.
[[nodiscard]] std::unique_ptr<Map3DImpl> makeSyntheticMap(std::size_t nx, std::size_t ny, std::size_t nz,
                                                          types::MapConfig config,
                                                          types::VoxelOccupancy fill = types::VoxelOccupancy::Empty);

// Convenience: a synthetic map with zero offset and the given resolution,
// sized exactly to its own boundaries (boundaries run 0..nx*res on each axis).
[[nodiscard]] std::unique_ptr<Map3DImpl> makeSyntheticMap(std::size_t nx, std::size_t ny, std::size_t nz,
                                                          PhysicalLength resolution,
                                                          types::VoxelOccupancy fill = types::VoxelOccupancy::Empty);

} // namespace drone_mapper::test_support
