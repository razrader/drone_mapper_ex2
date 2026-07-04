#include <drone_mapper/Map3DImpl.h>

#include <cmath>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace drone_mapper {

// ============================================================
// Skeleton code (unchanged)
// ============================================================

Map3DImpl::Map3DImpl(std::shared_ptr<NpyArray> map_ptr)
    : Map3DImpl(std::move(map_ptr), types::MapConfig{}) {}

Map3DImpl::Map3DImpl(std::shared_ptr<NpyArray> map_ptr, const types::MapConfig map_config)
    : map_(std::move(map_ptr)),
      config_(map_config) {
    if (!map_) {
        throw std::invalid_argument("Map3DImpl requires a valid map pointer.");
    }
}

types::MapConfig Map3DImpl::getMapConfig() const {
    return config_;
}

// ============================================================
// Implemented code
// ============================================================

namespace {

// Converts a world-space Position3D to voxel indices (x, y, z) using offset and resolution.
// Must only be called after isInBounds() confirms the position is valid.
std::tuple<size_t, size_t, size_t> worldToVoxel(const Position3D& pos, const types::MapConfig& config) {
    const double res = config.resolution.force_numerical_value_in(cm);
    const double wx = pos.x.force_numerical_value_in(cm) - config.offset.x.force_numerical_value_in(cm);
    const double wy = pos.y.force_numerical_value_in(cm) - config.offset.y.force_numerical_value_in(cm);
    const double wz = pos.z.force_numerical_value_in(cm) - config.offset.z.force_numerical_value_in(cm);
    return {
        static_cast<size_t>(std::floor(wx / res)),
        static_cast<size_t>(std::floor(wy / res)),
        static_cast<size_t>(std::floor(wz / res)),
    };
}

} // namespace

// Converts world position to voxel index and reads occupancy from the NpyArray.
types::VoxelOccupancy Map3DImpl::atVoxel(const Position3D& pos) const {
    if (!isInBounds(pos)) {
        return types::VoxelOccupancy::OutOfBounds;
    }

    const auto& shape = map_->Shape();
    if (shape.size() < 3 || map_->IsEmpty()) {
        return types::VoxelOccupancy::OutOfBounds;
    }

    const auto [vx, vy, vz] = worldToVoxel(pos, config_);
    if (vx >= shape[0] || vy >= shape[1] || vz >= shape[2]) {
        return types::VoxelOccupancy::OutOfBounds;
    }

    const size_t linear = vx * shape[1] * shape[2] + vy * shape[2] + vz;
    // Raw bytes are stored unsigned (uint8_t); reinterpreting as int8_t is
    // what recovers the negative VoxelOccupancy states (Unmapped=-1,
    // OutOfBounds=-2, PotentiallyOccupied=-3) from their two's-complement
    // encoding (255, 254, 253).
    const auto raw = static_cast<int8_t>(map_->Data<uint8_t>()[linear]);
    switch (raw) {
    case static_cast<int8_t>(types::VoxelOccupancy::Occupied):
    case static_cast<int8_t>(types::VoxelOccupancy::Empty):
    case static_cast<int8_t>(types::VoxelOccupancy::Unmapped):
    case static_cast<int8_t>(types::VoxelOccupancy::OutOfBounds):
    case static_cast<int8_t>(types::VoxelOccupancy::PotentiallyOccupied):
        return static_cast<types::VoxelOccupancy>(raw);
    default:
        // Input maps may originate from tools unaware of our VoxelOccupancy
        // encoding (e.g. Minecraft-style block-type IDs, as the assignment's
        // "as used by Minecraft" input-file note implies). Confirmed with
        // course staff: any value greater than Occupied(1) denotes some kind
        // of solid block and should be clamped to Occupied, not rejected.
        if (raw > static_cast<int8_t>(types::VoxelOccupancy::Occupied)) {
            return types::VoxelOccupancy::Occupied;
        }
        throw std::runtime_error("Map3DImpl::atVoxel: unexpected voxel value " + std::to_string(raw));
    }
}

// Checks if position falls within the configured mapping boundaries.
//
// Bounds are half-open ([min, max)) on every axis to match how the voxel
// grid is actually sized/indexed: shape is computed via
// ceil((max-min)/resolution) and indices via floor((pos-offset)/resolution)
// (SimulationRunFactoryImpl.cpp, worldToVoxel above) - a position exactly at
// max maps to voxel index `shape`, one past the last valid index. Treating
// max as inclusive here previously let such positions pass isInBounds only
// to be silently rejected by atVoxel/set's own shape check right after -
// ScanResultToVoxels.cpp's setIfStronger() relied on isInBounds to decide
// whether a scan sample was a real observation, so a sample landing exactly
// on the boundary edge (an ordinary occurrence when boundaries are authored
// as exact multiples of the resolution, as every fixture in inputs/ does)
// was reported to atVoxel as OutOfBounds and then set() would silently
// no-op, permanently losing that boundary voxel's observation.
bool Map3DImpl::isInBounds(const Position3D& pos) const {
    const auto& b = config_.boundaries;
    return pos.x >= b.min_x && pos.x < b.max_x
        && pos.y >= b.min_y && pos.y < b.max_y
        && pos.z >= b.min_height && pos.z < b.max_height;
}

// Converts world position to voxel index and writes the occupancy value into the NpyArray.
void Map3DImpl::set(const Position3D& pos, types::VoxelOccupancy value) {
    if (!isInBounds(pos)) {
        return;
    }

    const auto& shape = map_->Shape();
    if (shape.size() < 3 || map_->IsEmpty()) {
        return;
    }

    const auto [vx, vy, vz] = worldToVoxel(pos, config_);
    if (vx >= shape[0] || vy >= shape[1] || vz >= shape[2]) {
        return;
    }

    const size_t linear = vx * shape[1] * shape[2] + vy * shape[2] + vz;
    map_->Data<uint8_t>()[linear] = static_cast<uint8_t>(static_cast<int>(value));
}

// Persists the NpyArray to a .npy file via TinyNPY.
void Map3DImpl::save(const std::filesystem::path& path) const {
    if (map_->IsEmpty()) {
        return;
    }
    auto err = map_->SaveNPY(path.string());
    if (err) {
        throw std::runtime_error(std::string("Failed to save map: ") + err);
    }
}

} // namespace drone_mapper
