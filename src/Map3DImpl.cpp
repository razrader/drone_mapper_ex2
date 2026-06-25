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
    const auto raw = static_cast<int8_t>(map_->Data<uint8_t>()[linear]);
    switch (raw) {
    case static_cast<int8_t>(types::VoxelOccupancy::Occupied):
    case static_cast<int8_t>(types::VoxelOccupancy::Empty):
    case static_cast<int8_t>(types::VoxelOccupancy::Unmapped):
    case static_cast<int8_t>(types::VoxelOccupancy::OutOfBounds):
    case static_cast<int8_t>(types::VoxelOccupancy::PotentiallyOccupied):
        return static_cast<types::VoxelOccupancy>(raw);
    default:
        throw std::runtime_error("Map3DImpl::atVoxel: unexpected voxel value " + std::to_string(raw));
    }
}

// Checks if position falls within the configured mapping boundaries.
bool Map3DImpl::isInBounds(const Position3D& pos) const {
    const auto& b = config_.boundaries;
    return pos.x >= b.min_x && pos.x <= b.max_x
        && pos.y >= b.min_y && pos.y <= b.max_y
        && pos.z >= b.min_height && pos.z <= b.max_height;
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
