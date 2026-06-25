#include <drone_mapper/MapsComparison.h>
#include <drone_mapper/Map3DImpl.h>

#include <TinyNPY.h>
#include <yaml-cpp/yaml.h>

#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

using namespace drone_mapper;

// Builds a MapConfig from the NPY shape, using the given resolution and offset.
types::MapConfig configFromShape(const NpyArray::shape_t& shape,
                                  PhysicalLength resolution,
                                  const Position3D& offset) {
    const double res = resolution.force_numerical_value_in(cm);
    const double ox = offset.x.force_numerical_value_in(cm);
    const double oy = offset.y.force_numerical_value_in(cm);
    const double oz = offset.z.force_numerical_value_in(cm);

    return types::MapConfig{
        types::MappingBounds{
            ox * x_extent[cm],
            (ox + static_cast<double>(shape[0]) * res) * x_extent[cm],
            oy * y_extent[cm],
            (oy + static_cast<double>(shape[1]) * res) * y_extent[cm],
            oz * z_extent[cm],
            (oz + static_cast<double>(shape[2]) * res) * z_extent[cm],
        },
        offset,
        resolution,
    };
}

// Loads and validates a .npy voxel file, throwing on failure.
std::shared_ptr<NpyArray> loadNpy(const std::string& path) {
    auto npy = std::make_shared<NpyArray>();
    auto err = npy->LoadNPY(path);
    if (err) {
        throw std::runtime_error("Failed to load '" + path + "': " + err);
    }
    return npy;
}

constexpr const char* CONFIG_PREFIX = "comparison_config=";

} // namespace

// Compares two .npy voxel maps and prints the similarity score (0–100) to stdout.
// On error prints -1 to stdout and the message to stderr.
int main(int argc, char** argv) {
    if (argc < 3 || argc > 4) {
        std::cout << "-1\n";
        std::cerr << "Usage: maps_comparison <origin_map> <target_map> [comparison_config=<path>]\n";
        return 1;
    }

    try {
        // Defaults: 1 cm resolution, zero offset.
        PhysicalLength resolution = 1.0 * cm;
        Position3D offset{};

        // Parse optional comparison config YAML.
        if (argc == 4) {
            std::string arg{argv[3]};
            if (arg.rfind(CONFIG_PREFIX, 0) != 0) {
                throw std::runtime_error("Third argument must start with 'comparison_config='");
            }
            auto config_path = arg.substr(std::strlen(CONFIG_PREFIX));
            const YAML::Node root = YAML::LoadFile(config_path);
            if (root["resolution_cm"]) {
                resolution = root["resolution_cm"].as<double>() * cm;
            }
            if (root["offset"]) {
                const auto& o = root["offset"];
                offset = Position3D{
                    o["x_cm"].as<double>(0.0) * x_extent[cm],
                    o["y_cm"].as<double>(0.0) * y_extent[cm],
                    o["height_cm"].as<double>(0.0) * z_extent[cm],
                };
            }
        }

        // Load both maps and build configs with shared resolution/offset.
        auto origin_npy = loadNpy(argv[1]);
        auto target_npy = loadNpy(argv[2]);

        auto origin_config = configFromShape(origin_npy->Shape(), resolution, offset);
        Map3DImpl origin_map(std::move(origin_npy), origin_config);

        auto target_config = configFromShape(target_npy->Shape(), resolution, offset);
        Map3DImpl target_map(std::move(target_npy), target_config);

        IMap3D* targets[] = {&target_map};
        auto scores = MapsComparison::compare(
            origin_map, std::vector<IMap3D*>(std::begin(targets), std::end(targets)));

        std::cout << scores[0] << "\n";
    } catch (const std::exception& e) {
        std::cout << "-1\n";
        std::cerr << e.what() << "\n";
        return 1;
    }

    return 0;
}
