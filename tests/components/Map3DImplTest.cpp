#include <drone_mapper/Map3DImpl.h>

#include <tests/support/SyntheticMap.h>

#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>

// Component test for Map3DImpl - despite being the single most heavily used
// class in the codebase (every other component test builds its maps through
// it, via test_support::makeSyntheticMap), it had no test file of its own
// covering its own documented fallback/default/error-kind behavior: the
// null-pointer constructor guard, the default (zero-sized) MapConfig
// fallback, the half-open-bounds convention, the raw->VoxelOccupancy
// clamping fallback for out-of-range input map values (Map3DImpl::atVoxel
// clamps unrecognized raw values >1 to Occupied), and the
// genuinely-invalid-value error path.

namespace drone_mapper {
namespace {

constexpr double kResolutionCm = 10.0;
constexpr std::size_t kGridSide = 5; // 50cm cube.

std::shared_ptr<NpyArray> makeRawNpy(std::size_t nx, std::size_t ny, std::size_t nz) {
    auto npy = std::make_shared<NpyArray>(NpyArray::shape_t{nx, ny, nz}, std::size_t{1}, char{1});
    npy->Allocate();
    std::memset(npy->Data(), 0, npy->SizeBytes()); // 0 == Empty everywhere.
    return npy;
}

types::MapConfig makeConfig(std::size_t nx, std::size_t ny, std::size_t nz) {
    types::MapConfig config;
    config.resolution = kResolutionCm * cm;
    config.offset = Position3D{};
    config.boundaries = types::MappingBounds{
        0.0 * x_extent[cm], static_cast<double>(nx) * kResolutionCm * x_extent[cm],
        0.0 * y_extent[cm], static_cast<double>(ny) * kResolutionCm * y_extent[cm],
        0.0 * z_extent[cm], static_cast<double>(nz) * kResolutionCm * z_extent[cm],
    };
    return config;
}

Position3D cellCenter(std::size_t ix, std::size_t iy, std::size_t iz) {
    return Position3D{(static_cast<double>(ix) + 0.5) * kResolutionCm * x_extent[cm],
                      (static_cast<double>(iy) + 0.5) * kResolutionCm * y_extent[cm],
                      (static_cast<double>(iz) + 0.5) * kResolutionCm * z_extent[cm]};
}

TEST(Map3DImpl, ConstructorThrowsOnANullMapPointer) {
    EXPECT_THROW({ Map3DImpl map(nullptr); }, std::invalid_argument);
}

// The single-argument constructor (kept from the original skeleton) defaults
// to a zero-sized MapConfig - every boundary is [0,0), which is empty on
// every axis, so isInBounds must reject *every* position, not just ones
// outside some nonzero default range.
TEST(Map3DImpl, SingleArgConstructorDefaultsToAZeroSizedMapWhereNothingIsInBounds) {
    Map3DImpl map(makeRawNpy(kGridSide, kGridSide, kGridSide));

    EXPECT_FALSE(map.isInBounds(Position3D{}));
    EXPECT_FALSE(map.isInBounds(cellCenter(0, 0, 0)));
    EXPECT_EQ(map.atVoxel(Position3D{}), types::VoxelOccupancy::OutOfBounds);
}

TEST(Map3DImpl, BoundsAreHalfOpenMinInclusiveMaxExclusive) {
    const auto config = makeConfig(kGridSide, kGridSide, kGridSide);
    Map3DImpl map(makeRawNpy(kGridSide, kGridSide, kGridSide), config);

    EXPECT_TRUE(map.isInBounds(Position3D{0.0 * x_extent[cm], 0.0 * y_extent[cm], 0.0 * z_extent[cm]}));
    const double side_cm = static_cast<double>(kGridSide) * kResolutionCm;
    EXPECT_FALSE(map.isInBounds(Position3D{side_cm * x_extent[cm], 0.0 * y_extent[cm], 0.0 * z_extent[cm]}))
        << "position exactly at max_x must be OutOfBounds, not the start of a phantom next cell";
    EXPECT_FALSE(map.isInBounds(Position3D{-1.0 * x_extent[cm], 0.0 * y_extent[cm], 0.0 * z_extent[cm]}));
}

TEST(Map3DImpl, SetThenAtVoxelRoundTripsAtACellCenter) {
    const auto config = makeConfig(kGridSide, kGridSide, kGridSide);
    Map3DImpl map(makeRawNpy(kGridSide, kGridSide, kGridSide), config);

    const Position3D target = cellCenter(2, 3, 1);
    ASSERT_EQ(map.atVoxel(target), types::VoxelOccupancy::Empty);
    map.set(target, types::VoxelOccupancy::Occupied);
    EXPECT_EQ(map.atVoxel(target), types::VoxelOccupancy::Occupied);
}

TEST(Map3DImpl, SetOutOfBoundsIsASilentNoOpAndLeavesTheMapUnchanged) {
    const auto config = makeConfig(kGridSide, kGridSide, kGridSide);
    Map3DImpl map(makeRawNpy(kGridSide, kGridSide, kGridSide), config);

    const Position3D outside{1000.0 * x_extent[cm], 1000.0 * y_extent[cm], 1000.0 * z_extent[cm]};
    EXPECT_NO_THROW(map.set(outside, types::VoxelOccupancy::Occupied));
    // Every real cell must still read back Empty - the no-op didn't corrupt
    // anything by, say, wrapping the out-of-range index back into bounds.
    for (std::size_t ix = 0; ix < kGridSide; ++ix) {
        for (std::size_t iy = 0; iy < kGridSide; ++iy) {
            for (std::size_t iz = 0; iz < kGridSide; ++iz) {
                ASSERT_EQ(map.atVoxel(cellCenter(ix, iy, iz)), types::VoxelOccupancy::Empty);
            }
        }
    }
}

// Documented fallback: input maps may come from external tools using
// Minecraft/ClassicCube-style block-type IDs, so any raw value greater than
// Occupied(1) is clamped to Occupied rather than rejected.
TEST(Map3DImpl, AtVoxelClampsAnUnrecognizedRawValueAboveOccupiedToOccupied) {
    auto npy = makeRawNpy(kGridSide, kGridSide, kGridSide);
    npy->Data<uint8_t>()[0] = 42; // an arbitrary "solid block" ID greater than Occupied(1).
    Map3DImpl map(npy, makeConfig(kGridSide, kGridSide, kGridSide));

    EXPECT_EQ(map.atVoxel(cellCenter(0, 0, 0)), types::VoxelOccupancy::Occupied);
}

// Genuinely out-of-range raw values (not one of the five named
// VoxelOccupancy states, and not a "solid block ID" above Occupied) have no
// defined meaning - this must fail loudly, not silently misclassify.
TEST(Map3DImpl, AtVoxelThrowsOnARawValueBelowThePotentiallyOccupiedFloor) {
    auto npy = makeRawNpy(kGridSide, kGridSide, kGridSide);
    npy->Data<uint8_t>()[0] = static_cast<uint8_t>(static_cast<int8_t>(-4)); // below PotentiallyOccupied(-3).
    Map3DImpl map(npy, makeConfig(kGridSide, kGridSide, kGridSide));

    EXPECT_THROW({ (void)map.atVoxel(cellCenter(0, 0, 0)); }, std::runtime_error);
}

// A map backed by an empty (never-allocated) NpyArray is a legal
// Map3DImpl (the constructor only guards against a null *pointer*, not an
// empty *array*) - every read/write on it must degrade to the same safe
// fallback as being out of bounds, not crash on a null data pointer.
TEST(Map3DImpl, AnEmptyBackingArrayDegradesToOutOfBoundsAndNoOpWrites) {
    auto empty_npy = std::make_shared<NpyArray>(); // default-constructed: IsEmpty() == true.
    Map3DImpl map(empty_npy, makeConfig(kGridSide, kGridSide, kGridSide));

    const Position3D target = cellCenter(0, 0, 0);
    EXPECT_EQ(map.atVoxel(target), types::VoxelOccupancy::OutOfBounds);
    EXPECT_NO_THROW(map.set(target, types::VoxelOccupancy::Occupied));
    EXPECT_NO_THROW(map.save(std::filesystem::temp_directory_path() / "map3d_empty_save_test.npy"));
}

TEST(Map3DImpl, SaveThenReloadRoundTripsEveryVoxel) {
    const auto config = makeConfig(kGridSide, kGridSide, kGridSide);
    auto map = test_support::makeSyntheticMap(kGridSide, kGridSide, kGridSide, config, types::VoxelOccupancy::Empty);
    map->set(cellCenter(1, 1, 1), types::VoxelOccupancy::Occupied);
    map->set(cellCenter(4, 0, 2), types::VoxelOccupancy::Unmapped);

    const auto path = std::filesystem::temp_directory_path() / "map3d_roundtrip_test.npy";
    map->save(path);

    auto reloaded_npy = std::make_shared<NpyArray>();
    ASSERT_EQ(reloaded_npy->LoadNPY(path.string()), nullptr);
    Map3DImpl reloaded(reloaded_npy, config);

    EXPECT_EQ(reloaded.atVoxel(cellCenter(1, 1, 1)), types::VoxelOccupancy::Occupied);
    EXPECT_EQ(reloaded.atVoxel(cellCenter(4, 0, 2)), types::VoxelOccupancy::Unmapped);
    EXPECT_EQ(reloaded.atVoxel(cellCenter(2, 2, 2)), types::VoxelOccupancy::Empty);
}

TEST(Map3DImpl, GetMapConfigReturnsExactlyWhatWasConstructedWith) {
    const auto config = makeConfig(kGridSide, kGridSide, kGridSide);
    Map3DImpl map(makeRawNpy(kGridSide, kGridSide, kGridSide), config);

    const auto reported = map.getMapConfig();
    EXPECT_EQ(reported.resolution, config.resolution);
    EXPECT_EQ(reported.boundaries.max_x, config.boundaries.max_x);
    EXPECT_EQ(reported.offset.x, config.offset.x);
}

} // namespace
} // namespace drone_mapper
