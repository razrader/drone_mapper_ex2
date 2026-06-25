#include <drone_mapper/Map3DImpl.h>
#include <iostream>
#include <memory>
#include <cassert>

using namespace drone_mapper;

int main() {
    // Load single_voxel_x2_y4_z2.npy — occupied at index [2,4,2]
    // With resolution=10cm and offset=(0,0,0), world pos should be (20-29, 40-49, 20-29)
    auto npy = std::make_shared<NpyArray>();
    auto err = npy->LoadNPY("data_maps/single_voxel_x2_y4_z2.npy");
    if (err) { std::cerr << "Load failed: " << err << "\n"; return 1; }

    const auto& shape = npy->Shape();
    std::cout << "Shape: " << shape[0] << "x" << shape[1] << "x" << shape[2] << "\n";

    types::MapConfig config;
    config.resolution = 10.0 * cm;
    config.offset = Position3D{};
    config.boundaries = types::MappingBounds{
        0.0 * x_extent[cm], 50.0 * x_extent[cm],
        0.0 * y_extent[cm], 50.0 * y_extent[cm],
        0.0 * z_extent[cm], 50.0 * z_extent[cm],
    };

    Map3DImpl map(npy, config);

    // Voxel [2,4,2] with res=10cm → world center at (25, 45, 25)
    auto result = map.atVoxel(Position3D{25.0 * x_extent[cm], 45.0 * y_extent[cm], 25.0 * z_extent[cm]});
    std::cout << "atVoxel(25,45,25) = " << static_cast<int>(result) << " (expect 1=Occupied)\n";
    assert(result == types::VoxelOccupancy::Occupied);

    // Empty voxel at [0,0,0] → world (5, 5, 5)
    result = map.atVoxel(Position3D{5.0 * x_extent[cm], 5.0 * y_extent[cm], 5.0 * z_extent[cm]});
    std::cout << "atVoxel(5,5,5) = " << static_cast<int>(result) << " (expect 0=Empty)\n";
    assert(result == types::VoxelOccupancy::Empty);

    // Out of bounds
    result = map.atVoxel(Position3D{-5.0 * x_extent[cm], 5.0 * y_extent[cm], 5.0 * z_extent[cm]});
    std::cout << "atVoxel(-5,5,5) = " << static_cast<int>(result) << " (expect -2=OutOfBounds)\n";
    assert(result == types::VoxelOccupancy::OutOfBounds);

    // isInBounds
    std::cout << "isInBounds(25,45,25) = " << map.isInBounds(Position3D{25.0 * x_extent[cm], 45.0 * y_extent[cm], 25.0 * z_extent[cm]}) << " (expect 1)\n";
    std::cout << "isInBounds(-5,5,5) = " << map.isInBounds(Position3D{-5.0 * x_extent[cm], 5.0 * y_extent[cm], 5.0 * z_extent[cm]}) << " (expect 0)\n";

    // Test set
    map.set(Position3D{5.0 * x_extent[cm], 5.0 * y_extent[cm], 5.0 * z_extent[cm]}, types::VoxelOccupancy::Occupied);
    result = map.atVoxel(Position3D{5.0 * x_extent[cm], 5.0 * y_extent[cm], 5.0 * z_extent[cm]});
    std::cout << "After set(5,5,5)=Occupied: " << static_cast<int>(result) << " (expect 1=Occupied)\n";
    assert(result == types::VoxelOccupancy::Occupied);

    std::cout << "\nAll Map3DImpl tests passed!\n";
    return 0;
}
