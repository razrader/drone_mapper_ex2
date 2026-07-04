#include <drone_mapper/MapsComparison.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

// Component test for MapsComparison. The spec's own acceptance checks are
// used directly as test cases: identical maps -> 100, near-identical maps ->
// close to but not 100, very distinct maps -> close to 0, anything in
// between -> a reasonable (monotonic) result.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kSide = 10; // 1000 voxels total - big enough that a single flipped voxel is a small delta.

std::unique_ptr<Map3DImpl> makeCheckerboard(types::VoxelOccupancy a, types::VoxelOccupancy b) {
    auto map = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm, a);
    for (std::size_t x = 0; x < kSide; ++x) {
        for (std::size_t y = 0; y < kSide; ++y) {
            for (std::size_t z = 0; z < kSide; ++z) {
                if ((x + y + z) % 2 == 1) {
                    const Position3D pos{
                        (static_cast<double>(x) * kResolutionCm + 1.0) * x_extent[cm],
                        (static_cast<double>(y) * kResolutionCm + 1.0) * y_extent[cm],
                        (static_cast<double>(z) * kResolutionCm + 1.0) * z_extent[cm],
                    };
                    map->set(pos, b);
                }
            }
        }
    }
    return map;
}

TEST(MapsComparison, IdenticalMapsScoreExactlyOneHundred) {
    const auto origin = makeCheckerboard(types::VoxelOccupancy::Empty, types::VoxelOccupancy::Occupied);
    const auto target = makeCheckerboard(types::VoxelOccupancy::Empty, types::VoxelOccupancy::Occupied);

    const auto scores = MapsComparison::compare(*origin, {target.get()});
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_DOUBLE_EQ(scores[0], 100.0);
}

TEST(MapsComparison, SingleVoxelMismatchScoresCloseToButNotOneHundred) {
    const auto origin = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Empty);
    auto target = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                 types::VoxelOccupancy::Empty);
    target->set(Position3D{5.0 * x_extent[cm], 5.0 * y_extent[cm], 5.0 * z_extent[cm]},
                types::VoxelOccupancy::Occupied);

    const auto scores = MapsComparison::compare(*origin, {target.get()});
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_LT(scores[0], 100.0);
    EXPECT_GT(scores[0], 99.0); // 999/1000 voxels still match.
}

TEST(MapsComparison, CompletelyDistinctMapsScoreCloseToZero) {
    const auto origin = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Empty);
    const auto target = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Occupied);

    const auto scores = MapsComparison::compare(*origin, {target.get()});
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_DOUBLE_EQ(scores[0], 0.0);
}

TEST(MapsComparison, PartialOverlapScoresBetweenZeroAndOneHundred) {
    const auto origin = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Empty);
    auto target = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                 types::VoxelOccupancy::Empty);
    // Flip half the voxels (every x < kSide/2 plane) to Occupied.
    for (std::size_t x = 0; x < kSide / 2; ++x) {
        for (std::size_t y = 0; y < kSide; ++y) {
            for (std::size_t z = 0; z < kSide; ++z) {
                const Position3D pos{
                    (static_cast<double>(x) * kResolutionCm + 1.0) * x_extent[cm],
                    (static_cast<double>(y) * kResolutionCm + 1.0) * y_extent[cm],
                    (static_cast<double>(z) * kResolutionCm + 1.0) * z_extent[cm],
                };
                target->set(pos, types::VoxelOccupancy::Occupied);
            }
        }
    }

    const auto scores = MapsComparison::compare(*origin, {target.get()});
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_NEAR(scores[0], 50.0, 1.0);
}

TEST(MapsComparison, MultipleTargetsEachScoredIndependently) {
    const auto origin = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Empty);
    const auto identical_target = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                                  types::VoxelOccupancy::Empty);
    const auto distinct_target = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                                 types::VoxelOccupancy::Occupied);

    const auto scores = MapsComparison::compare(*origin, {identical_target.get(), distinct_target.get()});
    ASSERT_EQ(scores.size(), 2u);
    EXPECT_DOUBLE_EQ(scores[0], 100.0);
    EXPECT_DOUBLE_EQ(scores[1], 0.0);
}

TEST(MapsComparison, OutOfBoundsVoxelsAreExcludedFromScoring) {
    // Origin covers the full 10-cell cube; target's own boundaries only cover
    // half of it, so atVoxel() reports OutOfBounds for the other half -
    // those voxels must be excluded from the score rather than counted as
    // mismatches.
    const auto origin = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Empty);

    types::MapConfig half_config;
    half_config.resolution = kResolutionCm * cm;
    half_config.offset = Position3D{};
    half_config.boundaries = types::MappingBounds{
        0.0 * x_extent[cm], (kSide / 2) * kResolutionCm * x_extent[cm],
        0.0 * y_extent[cm], kSide * kResolutionCm * y_extent[cm],
        0.0 * z_extent[cm], kSide * kResolutionCm * z_extent[cm],
    };
    const auto half_target = test_support::makeSyntheticMap(kSide / 2, kSide, kSide, half_config,
                                                             types::VoxelOccupancy::Empty);

    const auto scores = MapsComparison::compare(*origin, {half_target.get()});
    ASSERT_EQ(scores.size(), 1u);
    // Every voxel actually compared matches (both Empty); the out-of-bounds
    // half must not drag the score down.
    EXPECT_DOUBLE_EQ(scores[0], 100.0);
}

TEST(MapsComparison, NoOverlappingVoxelsScoresOneHundredByConvention) {
    // If nothing could be compared (total == 0), compare() treats that as a
    // perfect (not undefined/zero) score - covers that explicit branch.
    const auto origin = test_support::makeSyntheticMap(kSide, kSide, kSide, kResolutionCm * cm,
                                                        types::VoxelOccupancy::Empty);

    // Boundaries (checked directly against world-frame positions by
    // isInBounds) and offset (used only to index into the backing array) are
    // both placed far away from the origin's own 0..100 range, consistently
    // with how every real MapConfig in this codebase relates the two (see
    // SimulationRunFactoryImpl::buildHiddenMapConfig / output_config: offset
    // always equals the boundaries' own minimum corner).
    types::MapConfig empty_overlap_config;
    empty_overlap_config.resolution = kResolutionCm * cm;
    empty_overlap_config.offset = Position3D{
        10000.0 * x_extent[cm], 10000.0 * y_extent[cm], 10000.0 * z_extent[cm]};
    empty_overlap_config.boundaries = types::MappingBounds{
        10000.0 * x_extent[cm], (10000.0 + kSide * kResolutionCm) * x_extent[cm],
        10000.0 * y_extent[cm], (10000.0 + kSide * kResolutionCm) * y_extent[cm],
        10000.0 * z_extent[cm], (10000.0 + kSide * kResolutionCm) * z_extent[cm],
    };
    const auto far_target = test_support::makeSyntheticMap(kSide, kSide, kSide, empty_overlap_config,
                                                            types::VoxelOccupancy::Empty);

    const auto scores = MapsComparison::compare(*origin, {far_target.get()});
    ASSERT_EQ(scores.size(), 1u);
    EXPECT_DOUBLE_EQ(scores[0], 100.0);
}

} // namespace
} // namespace drone_mapper
