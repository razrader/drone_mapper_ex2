#include <tests/support/SyntheticMap.h>

#include <algorithm>

namespace drone_mapper::test_support {

namespace {

constexpr size_t kOwnedWordSize = 1;
constexpr char kOwnedTypeChar = 1; // any positive value: NpyArray::OwnData() is `type > 0`.

} // namespace

std::unique_ptr<Map3DImpl> makeSyntheticMap(std::size_t nx, std::size_t ny, std::size_t nz,
                                            types::MapConfig config, types::VoxelOccupancy fill) {
    auto npy = std::make_shared<NpyArray>(NpyArray::shape_t{nx, ny, nz}, kOwnedWordSize, kOwnedTypeChar);
    npy->Allocate();
    const uint8_t fill_byte = static_cast<uint8_t>(static_cast<int>(fill));
    uint8_t* data = npy->Data<uint8_t>();
    std::fill(data, data + npy->SizeBytes(), fill_byte);
    return std::make_unique<Map3DImpl>(std::move(npy), config);
}

std::unique_ptr<Map3DImpl> makeSyntheticMap(std::size_t nx, std::size_t ny, std::size_t nz,
                                            PhysicalLength resolution, types::VoxelOccupancy fill) {
    const double res_cm = resolution.force_numerical_value_in(cm);
    types::MapConfig config;
    config.resolution = resolution;
    config.offset = Position3D{};
    config.boundaries = types::MappingBounds{
        0.0 * x_extent[cm], static_cast<double>(nx) * res_cm * x_extent[cm],
        0.0 * y_extent[cm], static_cast<double>(ny) * res_cm * y_extent[cm],
        0.0 * z_extent[cm], static_cast<double>(nz) * res_cm * z_extent[cm],
    };
    return makeSyntheticMap(nx, ny, nz, config, fill);
}

} // namespace drone_mapper::test_support
