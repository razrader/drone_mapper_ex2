#include <TinyNPY.h>
#include <iostream>
#include <string>

int main() {
    const std::string files[] = {
        "data_maps/single_voxel_x2_y4_z2.npy",
        "data_maps/single_voxel_x4_y4_z4.npy",
        "data_maps/five_voxels_y4_pattern.npy",
        "data_maps/two_full_x_planes_plus_upper_pattern.npy",
    };

    for (const auto& f : files) {
        NpyArray arr;
        auto err = arr.LoadNPY(f);
        if (err) { std::cerr << f << ": " << err << "\n"; continue; }

        const auto& shape = arr.Shape();
        std::cout << f << ": shape=(";
        for (size_t i = 0; i < shape.size(); ++i) {
            if (i) std::cout << ",";
            std::cout << shape[i];
        }
        std::cout << ") wordSize=" << arr.SizeValueBytes()
                  << " type=" << arr.Type()
                  << " fortran=" << arr.ColMajor() << "\n";

        if (arr.SizeValueBytes() == 1) {
            const auto* data = arr.Data<int8_t>();
            for (size_t x = 0; x < shape[0]; ++x) {
                for (size_t y = 0; y < shape[1]; ++y) {
                    for (size_t z = 0; z < shape[2]; ++z) {
                        size_t idx = x * shape[1] * shape[2] + y * shape[2] + z;
                        if (data[idx] != 0) {
                            std::cout << "  [" << x << "," << y << "," << z
                                      << "] = " << static_cast<int>(data[idx]) << "\n";
                        }
                    }
                }
            }
        }
        std::cout << "\n";
    }
    return 0;
}
