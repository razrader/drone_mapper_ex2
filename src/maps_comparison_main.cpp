#include <drone_mapper/MapsComparison.h>
#include <drone_mapper/Map3DImpl.h>
#include <drone_mapper/io/ComparisonConfigParser.h>

#include <TinyNPY.h>

#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

using namespace drone_mapper;

// Builds a MapConfig from the NPY shape, using the given resolution/offset,
// and boundaries if the comparison_config supplied any (otherwise the full
// shape, as before).
types::MapConfig configFromShape(const NpyArray::shape_t& shape,
                                  const io::ComparisonMapSpec& spec) {
    if (spec.boundaries.has_value()) {
        return types::MapConfig{*spec.boundaries, spec.offset, spec.resolution};
    }

    const double res = spec.resolution.force_numerical_value_in(cm);
    const double ox = spec.offset.x.force_numerical_value_in(cm);
    const double oy = spec.offset.y.force_numerical_value_in(cm);
    const double oz = spec.offset.z.force_numerical_value_in(cm);

    return types::MapConfig{
        types::MappingBounds{
            ox * x_extent[cm],
            (ox + static_cast<double>(shape[0]) * res) * x_extent[cm],
            oy * y_extent[cm],
            (oy + static_cast<double>(shape[1]) * res) * y_extent[cm],
            oz * z_extent[cm],
            (oz + static_cast<double>(shape[2]) * res) * z_extent[cm],
        },
        spec.offset,
        spec.resolution,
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
        // Defaults: both maps share 1cm resolution, zero offset, and
        // boundaries derived from their own .npy shape - used verbatim when
        // no comparison_config is given (spec: "assume both maps share the
        // same offset, boundaries and resolution").
        io::ComparisonConfig config;

        if (argc == 4) {
            std::string arg{argv[3]};
            if (arg.rfind(CONFIG_PREFIX, 0) != 0) {
                throw std::runtime_error("Third argument must start with 'comparison_config='");
            }
            auto config_path = arg.substr(std::strlen(CONFIG_PREFIX));
            config = io::parseComparisonConfig(config_path);
        }

        // Load both maps and build each its own config - origin and target
        // may have independent offsets/boundaries (matching resolution is
        // still required; see parseComparisonConfig).
        auto origin_npy = loadNpy(argv[1]);
        auto target_npy = loadNpy(argv[2]);

        auto origin_config = configFromShape(origin_npy->Shape(), config.original);
        Map3DImpl origin_map(std::move(origin_npy), origin_config);

        auto target_config = configFromShape(target_npy->Shape(), config.target);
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
