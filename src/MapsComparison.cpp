#include <drone_mapper/MapsComparison.h>
#include <drone_mapper/ScoringConstants.h>

namespace drone_mapper {

// ============================================================
// Implemented code
// ============================================================

// Scores each target map against the origin by voxel-by-voxel comparison.
// LIMITATION: Unmapped voxels that are unreachable by the drone (behind walls)
// penalize the score. BFS reachability would fix this, but the signature lacks
// drone start position. See PLAN.md "BFS reachability scoring".
std::vector<double> MapsComparison::compare(const IMap3D& original,
                               const std::vector<IMap3D*> targets) {
    const auto config = original.getMapConfig();
    const auto& b = config.boundaries;
    const double res = config.resolution.force_numerical_value_in(cm);
    const double min_x = b.min_x.force_numerical_value_in(cm);
    const double max_x = b.max_x.force_numerical_value_in(cm);
    const double min_y = b.min_y.force_numerical_value_in(cm);
    const double max_y = b.max_y.force_numerical_value_in(cm);
    const double min_z = b.min_height.force_numerical_value_in(cm);
    const double max_z = b.max_height.force_numerical_value_in(cm);

    std::vector<double> scores;
    scores.reserve(targets.size());

    for (const auto* target : targets) {
        std::size_t matches = 0;
        std::size_t total = 0;

        for (double x = min_x; x < max_x; x += res) {
            for (double y = min_y; y < max_y; y += res) {
                for (double z = min_z; z < max_z; z += res) {
                    const Position3D pos{
                        x * x_extent[cm],
                        y * y_extent[cm],
                        z * z_extent[cm],
                    };

                    const auto origin_val = original.atVoxel(pos);
                    if (origin_val == types::VoxelOccupancy::OutOfBounds) {
                        continue;
                    }

                    const auto target_val = target->atVoxel(pos);
                    if (target_val == types::VoxelOccupancy::OutOfBounds) {
                        continue;
                    }

                    ++total;
                    if (origin_val == target_val) {
                        ++matches;
                    }
                }
            }
        }

        scores.push_back(total > 0 ? (static_cast<double>(matches) / static_cast<double>(total)) * kMaxScore : kMaxScore);
    }

    return scores;
}

} // namespace drone_mapper
