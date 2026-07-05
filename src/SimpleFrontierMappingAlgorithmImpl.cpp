#include <drone_mapper/SimpleFrontierMappingAlgorithmImpl.h>
#include <drone_mapper/IMap3D.h>

#include <mp-units/systems/si/math.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>

namespace drone_mapper {

namespace {

constexpr double kEpsilonCm = 1e-3;
constexpr double kEpsilonDeg = 1e-6;

double normalizeDeg(double value) {
    while (value > 180.0) value -= 360.0;
    while (value <= -180.0) value += 360.0;
    return value;
}

types::MappingStepCommand rotateCommand(double signed_deg) {
    return types::MappingStepCommand{
        types::MovementCommand{
            types::MovementCommandType::Rotate,
            signed_deg >= 0.0 ? types::RotationDirection::Left : types::RotationDirection::Right,
            std::abs(signed_deg) * horizontal_angle[deg],
            0.0 * cm,
        },
        std::nullopt,
        types::AlgorithmStatus::Working,
    };
}

types::MappingStepCommand advanceCommand(double distance_cm) {
    return types::MappingStepCommand{
        types::MovementCommand{
            types::MovementCommandType::Advance,
            types::RotationDirection::Left,
            0.0 * horizontal_angle[deg],
            distance_cm * cm,
        },
        std::nullopt,
        types::AlgorithmStatus::Working,
    };
}

types::MappingStepCommand elevateCommand(double signed_distance_cm) {
    return types::MappingStepCommand{
        types::MovementCommand{
            types::MovementCommandType::Elevate,
            types::RotationDirection::Left,
            0.0 * horizontal_angle[deg],
            signed_distance_cm * cm,
        },
        std::nullopt,
        types::AlgorithmStatus::Working,
    };
}

types::MappingStepCommand scanCommand(const Orientation& direction) {
    return types::MappingStepCommand{std::nullopt, direction, types::AlgorithmStatus::Working};
}

types::MappingStepCommand terminalCommand(bool unmapped_remains) {
    return types::MappingStepCommand{
        std::nullopt,
        std::nullopt,
        unmapped_remains ? types::AlgorithmStatus::FinishedWithUnmappableVoxels : types::AlgorithmStatus::Finished,
    };
}

// A drone's own radius bounds how many samples-per-resolution-cm are
// actually needed to keep the sampling-driven padding (spacing/2) from
// dominating check_r - see the identical helper (and its full derivation
// comment) in MockMovement.cpp, deliberately duplicated here rather than
// shared, for the same reason the rest of this class's safety geometry is
// duplicated: each safety authority stays independent.
struct SweepSampling {
    double check_r_cm;
    int samples_per_resolution;
};

SweepSampling computeSweepSampling(double radius_cm, double resolution_cm) {
    constexpr int kMaxSamplesPerResolution = 20;
    int samples_per_resolution = kMaxSamplesPerResolution;
    if (radius_cm > 1e-9) {
        samples_per_resolution = std::clamp(
            static_cast<int>(std::ceil(resolution_cm / (2.0 * radius_cm))), 1, kMaxSamplesPerResolution);
    }
    const double spacing_cm = resolution_cm / static_cast<double>(samples_per_resolution);
    return SweepSampling{radius_cm + spacing_cm * 0.5, samples_per_resolution};
}

constexpr std::array<double, 3> kEquatorialBandsDeg{-45.0, 0.0, 45.0};

// Caps the horizontal direction count for the same reason as
// MappingAlgorithmImpl's identical constant: a fine output resolution
// combined with a long lidar range would otherwise demand hundreds of scan
// commands per stop.
constexpr std::size_t kMaxHorizontalDirections = 360; // 1-degree spacing floor.

// TEMP (debugging aid, not part of the design - mirrors
// MappingAlgorithmImpl.cpp's identical helper): writes a minimal, valid
// .npy file (version 1.0, single unsigned byte per element, C order).
void writeNpyU1(const std::filesystem::path& path, std::size_t sx, std::size_t sy, std::size_t sz,
                const std::vector<std::uint8_t>& data) {
    std::ostringstream header_stream;
    header_stream << "{'descr': '|u1', 'fortran_order': False, 'shape': (" << sx << ", " << sy << ", " << sz
                  << "), }";
    std::string header = header_stream.str();
    const std::size_t prefix_before_header = 6 + 2 + 2;
    std::size_t total = prefix_before_header + header.size() + 1;
    const std::size_t pad = (64 - (total % 64)) % 64;
    header.append(pad, ' ');
    header += '\n';

    std::ofstream out(path, std::ios::binary);
    out.write("\x93NUMPY", 6);
    const char version[2] = {1, 0};
    out.write(version, 2);
    const auto header_len = static_cast<std::uint16_t>(header.size());
    out.write(reinterpret_cast<const char*>(&header_len), sizeof(header_len));
    out.write(header.data(), static_cast<std::streamsize>(header.size()));
    out.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
}

std::string jsonPos(const Position3D& p) {
    std::ostringstream oss;
    oss.precision(17);
    oss << "[" << p.x.force_numerical_value_in(cm) << "," << p.y.force_numerical_value_in(cm)
        << "," << p.z.force_numerical_value_in(cm) << "]";
    return oss.str();
}

} // namespace

// Sizes the horizontal heading count so adjacent scan directions leave no
// gap wider than one output voxel at the lidar's own farthest reach - see
// the header comment and MappingAlgorithmImpl::buildScanDirections (mirrored
// here, not shared, per this class's own safety-check duplication
// convention). Two independent requirements, tighter one wins:
// 1. FOV overlap at z_min: adjacent scan cones must overlap right next to
//    the drone.
// 2. Resolution coverage at z_max: beams diverge with distance, so
//    adjacent directions must be within atan2(resolution, z_max) of each
//    other to guarantee no gap wider than one output voxel even at the
//    farthest point ever scanned.
std::vector<Orientation> SimpleFrontierMappingAlgorithmImpl::buildScanDirections() const {
    const double z_min_cm = lidar_config_.z_min.force_numerical_value_in(cm);
    const double z_max_cm = lidar_config_.z_max.force_numerical_value_in(cm);
    const double d_cm = lidar_config_.d.force_numerical_value_in(cm);
    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);

    double fov_spacing_deg = 360.0; // sentinel: "no constraint from this requirement".
    if (lidar_config_.fov_circles > 1 && z_min_cm > 0.0) {
        const double outer_radius_cm = static_cast<double>(lidar_config_.fov_circles - 1) * d_cm;
        const HorizontalAngle half_angle{si::atan2(outer_radius_cm * cm, z_min_cm * cm)};
        fov_spacing_deg = 2.0 * half_angle.force_numerical_value_in(deg);
    }

    double resolution_spacing_deg = 360.0; // sentinel: "no constraint from this requirement".
    if (z_max_cm > 0.0 && res_cm > 0.0) {
        const HorizontalAngle resolution_angle{si::atan2(res_cm * cm, z_max_cm * cm)};
        resolution_spacing_deg = resolution_angle.force_numerical_value_in(deg);
    }

    const double spacing_deg = std::min(fov_spacing_deg, resolution_spacing_deg);
    const std::size_t horizontal_count =
        spacing_deg <= 0.0
            ? kMaxHorizontalDirections
            : std::clamp<std::size_t>(static_cast<std::size_t>(std::max(1.0, std::ceil(360.0 / spacing_deg))), 1,
                                      kMaxHorizontalDirections);

    std::vector<Orientation> directions;
    directions.reserve(kEquatorialBandsDeg.size() * horizontal_count);
    for (const double altitude_deg : kEquatorialBandsDeg) {
        for (std::size_t i = 0; i < horizontal_count; ++i) {
            const double horizontal_deg = 360.0 * static_cast<double>(i) / static_cast<double>(horizontal_count);
            directions.push_back(Orientation{horizontal_deg * horizontal_angle[deg], altitude_deg * altitude_angle[deg]});
        }
    }
    return directions;
}

SimpleFrontierMappingAlgorithmImpl::SimpleFrontierMappingAlgorithmImpl(
        const types::MissionConfigData& mission_config, const types::LidarConfigData& lidar_config,
        const types::DroneConfigData& drone_config, const IMap3D& output_map)
    : IMappingAlgorithm(mission_config, lidar_config, drone_config, output_map),
      scan_directions_(buildScanDirections()) {}

// Single safety authority - true continuous sphere-vs-AABB geometry
// (check_r via computeSweepSampling, not a flat radius+resolution/2 - see
// that helper's comment), the same math MockMovement's own
// checkPointCollision uses, so belief and reality can never diverge. Returns
// Empty when clear, or the occupancy of whatever's blocking - see header
// comment for why the non-Empty result matters on its own, not just as a
// boolean.
types::VoxelOccupancy SimpleFrontierMappingAlgorithmImpl::classifyBlockerNear(
        const Position3D& center, const std::map<std::array<long, 3>, double>& exempt) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double check_r = computeSweepSampling(drone_config_.radius.force_numerical_value_in(cm), res_cm).check_r_cm;
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    const double cx = center.x.force_numerical_value_in(cm);
    const double cy = center.y.force_numerical_value_in(cm);
    const double cz = center.z.force_numerical_value_in(cm);

    const auto steps = static_cast<long>(std::ceil(check_r / res_cm)) + 1;
    const auto cix = static_cast<long>(std::floor((cx - ox) / res_cm));
    const auto ciy = static_cast<long>(std::floor((cy - oy) / res_cm));
    const auto ciz = static_cast<long>(std::floor((cz - oz) / res_cm));
    const double check_r_sq = check_r * check_r;

    for (long dx = -steps; dx <= steps; ++dx) {
        for (long dy = -steps; dy <= steps; ++dy) {
            for (long dz = -steps; dz <= steps; ++dz) {
                const std::array<long, 3> index{cix + dx, ciy + dy, ciz + dz};
                const double x_min = ox + static_cast<double>(index[0]) * res_cm;
                const double y_min = oy + static_cast<double>(index[1]) * res_cm;
                const double z_min = oz + static_cast<double>(index[2]) * res_cm;
                const double x_max = x_min + res_cm;
                const double y_max = y_min + res_cm;
                const double z_max = z_min + res_cm;

                const Position3D cell_center{
                    ((x_min + x_max) * 0.5) * x_extent[cm],
                    ((y_min + y_max) * 0.5) * y_extent[cm],
                    ((z_min + z_max) * 0.5) * z_extent[cm],
                };
                const auto occ = output_map_.atVoxel(cell_center);
                if (occ == types::VoxelOccupancy::Empty) {
                    continue;
                }

                const double clamped_x = std::min(std::max(cx, x_min), x_max);
                const double clamped_y = std::min(std::max(cy, y_min), y_max);
                const double clamped_z = std::min(std::max(cz, z_min), z_max);
                const double dist_sq = (cx - clamped_x) * (cx - clamped_x)
                    + (cy - clamped_y) * (cy - clamped_y) + (cz - clamped_z) * (cz - clamped_z);
                if (dist_sq < check_r_sq) {
                    const auto exempt_it = exempt.find(index);
                    if (exempt_it != exempt.end() && dist_sq >= exempt_it->second) {
                        continue; // forgiven: no closer than when the exemption was granted.
                    }
                    return occ;
                }
            }
        }
    }
    return types::VoxelOccupancy::Empty;
}

// Collects every PotentiallyOccupied cell within check_r of `center` (unlike
// classifyBlockerNear, which stops at the first non-Empty cell of any kind)
// - builds the per-call exemption map from a live position, keyed by cell
// index with the squared distance from `center` at capture time. A forgiven
// cell only stays forgiven for samples that don't creep *closer* to it than
// the drone already was (see classifyBlockerNear's monotonic check) - a
// plain "forgiven or not" set let the drone gradually approach a real hazard
// one step at a time, each step individually "close to wherever it
// currently was" (found via a real reproduction: drone_large + lidar_short,
// ended in an actual MockMovement collision). Never cached, never permanent:
// see isPositionSafe's header comment for why this exists (a lidar beam
// closer than z_min marks its near segment PotentiallyOccupied, which can
// land within the drone's own safety margin at its own current position and
// otherwise permanently unsafe it). Only PotentiallyOccupied is ever
// eligible - Occupied is confirmed ground truth and must never be forgiven,
// Unmapped is genuinely unexplored, not a resolved ambiguity.
std::map<std::array<long, 3>, double> SimpleFrontierMappingAlgorithmImpl::nearbyNonEmptyCells(
        const Position3D& center) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double check_r = computeSweepSampling(drone_config_.radius.force_numerical_value_in(cm), res_cm).check_r_cm;
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    const double cx = center.x.force_numerical_value_in(cm);
    const double cy = center.y.force_numerical_value_in(cm);
    const double cz = center.z.force_numerical_value_in(cm);

    const auto steps = static_cast<long>(std::ceil(check_r / res_cm)) + 1;
    const auto cix = static_cast<long>(std::floor((cx - ox) / res_cm));
    const auto ciy = static_cast<long>(std::floor((cy - oy) / res_cm));
    const auto ciz = static_cast<long>(std::floor((cz - oz) / res_cm));
    const double check_r_sq = check_r * check_r;

    std::map<std::array<long, 3>, double> result;
    for (long dx = -steps; dx <= steps; ++dx) {
        for (long dy = -steps; dy <= steps; ++dy) {
            for (long dz = -steps; dz <= steps; ++dz) {
                const std::array<long, 3> index{cix + dx, ciy + dy, ciz + dz};
                const double x_min = ox + static_cast<double>(index[0]) * res_cm;
                const double y_min = oy + static_cast<double>(index[1]) * res_cm;
                const double z_min = oz + static_cast<double>(index[2]) * res_cm;
                const double x_max = x_min + res_cm;
                const double y_max = y_min + res_cm;
                const double z_max = z_min + res_cm;

                const Position3D cell_center{
                    ((x_min + x_max) * 0.5) * x_extent[cm],
                    ((y_min + y_max) * 0.5) * y_extent[cm],
                    ((z_min + z_max) * 0.5) * z_extent[cm],
                };
                // Only PotentiallyOccupied is eligible for exemption - see
                // the header comment.
                if (output_map_.atVoxel(cell_center) != types::VoxelOccupancy::PotentiallyOccupied) {
                    continue;
                }

                const double clamped_x = std::min(std::max(cx, x_min), x_max);
                const double clamped_y = std::min(std::max(cy, y_min), y_max);
                const double clamped_z = std::min(std::max(cz, z_min), z_max);
                const double dist_sq = (cx - clamped_x) * (cx - clamped_x)
                    + (cy - clamped_y) * (cy - clamped_y) + (cz - clamped_z) * (cz - clamped_z);
                if (dist_sq < check_r_sq) {
                    result.emplace(index, dist_sq);
                }
            }
        }
    }
    return result;
}

// SELF-ADJACENT HAZARD (see MappingAlgorithmImpl::isPositionSafe's identical
// note): without `exempt`, a lidar beam reporting "too close to measure"
// near the drone's own current position can permanently unsafe its own
// resting spot, and the drone can then never move at all. `exempt` - cells
// already within check_r of the drone's actual current live position - is
// only ever consulted as a fallback when the cell isn't genuinely safe, and
// its result is deliberately never cached into known_safe_cells_ (see
// below): it's only valid relative to wherever `exempt` came from, not a
// lasting property of the cell.
bool SimpleFrontierMappingAlgorithmImpl::isPositionSafe(
        const Position3D& center, const std::map<std::array<long, 3>, double>& exempt) const {
    const auto index = cellIndex(center);
    if (known_safe_cells_.contains(index)) {
        return true;
    }
    if (classifyBlockerNear(center) == types::VoxelOccupancy::Empty) {
        known_safe_cells_.insert(index);
        return true;
    }
    return !exempt.empty() && classifyBlockerNear(center, exempt) == types::VoxelOccupancy::Empty;
}

// Same spacing/reasoning as GreedyMappingAlgorithmImpl::isPathSafe: samples
// classifyBlockerNear every computeSweepSampling-derived step (not a flat
// resolution-cm step - see that helper's comment for why), uncached (these
// queries are generally off-grid, so cellIndex-keyed caching doesn't apply
// here the way it does for isPositionSafe's grid-aligned queries).
bool SimpleFrontierMappingAlgorithmImpl::isPathSafe(
        const Position3D& from, const Position3D& to,
        const std::map<std::array<long, 3>, double>& exempt) const {
    const double dx = (to.x - from.x).force_numerical_value_in(cm);
    const double dy = (to.y - from.y).force_numerical_value_in(cm);
    const double dz = (to.z - from.z).force_numerical_value_in(cm);
    const double distance_cm = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (distance_cm < 1e-9) {
        return classifyBlockerNear(to, exempt) == types::VoxelOccupancy::Empty;
    }

    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const auto sampling = computeSweepSampling(drone_config_.radius.force_numerical_value_in(cm), res_cm);
    const auto samples = static_cast<long>(
        std::ceil(distance_cm / res_cm * static_cast<double>(sampling.samples_per_resolution)));
    for (long i = 1; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Position3D sample{
            from.x + t * dx * x_extent[cm],
            from.y + t * dy * y_extent[cm],
            from.z + t * dz * z_extent[cm],
        };
        if (classifyBlockerNear(sample, exempt) != types::VoxelOccupancy::Empty) {
            return false;
        }
    }
    return true;
}

Orientation SimpleFrontierMappingAlgorithmImpl::bearingTo(const Position3D& from, const Position3D& to) const {
    const double dx = (to.x - from.x).force_numerical_value_in(cm);
    const double dy = (to.y - from.y).force_numerical_value_in(cm);
    return Orientation{
        HorizontalAngle{si::atan2(dy * cm, dx * cm)},
        0.0 * altitude_angle[deg],
    };
}

std::array<long, 3> SimpleFrontierMappingAlgorithmImpl::cellIndex(const Position3D& pos) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    return {
        static_cast<long>(std::floor((pos.x.force_numerical_value_in(cm) - ox) / res_cm)),
        static_cast<long>(std::floor((pos.y.force_numerical_value_in(cm) - oy) / res_cm)),
        static_cast<long>(std::floor((pos.z.force_numerical_value_in(cm) - oz) / res_cm)),
    };
}

Position3D SimpleFrontierMappingAlgorithmImpl::cellCenter(const std::array<long, 3>& index) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);
    return Position3D{
        (ox + (static_cast<double>(index[0]) + 0.5) * res_cm) * x_extent[cm],
        (oy + (static_cast<double>(index[1]) + 0.5) * res_cm) * y_extent[cm],
        (oz + (static_cast<double>(index[2]) + 0.5) * res_cm) * z_extent[cm],
    };
}

bool SimpleFrontierMappingAlgorithmImpl::bordersUnmappedFrontier(const std::array<long, 3>& index) const {
    static constexpr std::array<std::array<long, 3>, 6> kOffsets{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    }};
    // `index` is already known safe (isPositionSafe passed for it), so its
    // own face-neighbors can never themselves be Unmapped by direct
    // adjacency - see classifyBlockerNear's header comment. What matters is
    // whether a face-neighbor (one step outside the safe region, generally
    // unsafe itself) is unsafe specifically because Unmapped territory, not
    // a real obstacle, blocks it.
    for (const auto& offset : kOffsets) {
        const std::array<long, 3> neighbor{index[0] + offset[0], index[1] + offset[1], index[2] + offset[2]};
        if (classifyBlockerNear(cellCenter(neighbor)) == types::VoxelOccupancy::Unmapped) {
            return true;
        }
    }
    return false;
}

bool SimpleFrontierMappingAlgorithmImpl::hasEnoughUnmappedNearby(const Position3D& from) const {
    const double range_cm = lidar_config_.z_max.force_numerical_value_in(cm);
    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const auto reach = static_cast<long>(std::ceil(range_cm / res_cm));
    const auto center_index = cellIndex(from);

    int count = 0;
    for (long dx = -reach; dx <= reach; ++dx) {
        for (long dy = -reach; dy <= reach; ++dy) {
            for (long dz = -reach; dz <= reach; ++dz) {
                const std::array<long, 3> index{center_index[0] + dx, center_index[1] + dy, center_index[2] + dz};
                const Position3D center = cellCenter(index);
                if (output_map_.isInBounds(center) && output_map_.atVoxel(center) == types::VoxelOccupancy::Unmapped) {
                    if (++count >= kMinUnmappedForVantage) {
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

bool SimpleFrontierMappingAlgorithmImpl::anyUnmappedVoxelRemains() const {
    const auto& config = output_map_.getMapConfig();
    const auto& b = config.boundaries;
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);

    const auto ix0 = static_cast<long>(std::floor((b.min_x.force_numerical_value_in(cm) - ox) / res_cm));
    const auto ix1 = static_cast<long>(std::ceil((b.max_x.force_numerical_value_in(cm) - ox) / res_cm));
    const auto iy0 = static_cast<long>(std::floor((b.min_y.force_numerical_value_in(cm) - oy) / res_cm));
    const auto iy1 = static_cast<long>(std::ceil((b.max_y.force_numerical_value_in(cm) - oy) / res_cm));
    const auto iz0 = static_cast<long>(std::floor((b.min_height.force_numerical_value_in(cm) - oz) / res_cm));
    const auto iz1 = static_cast<long>(std::ceil((b.max_height.force_numerical_value_in(cm) - oz) / res_cm));

    for (long ix = ix0; ix <= ix1; ++ix) {
        for (long iy = iy0; iy <= iy1; ++iy) {
            for (long iz = iz0; iz <= iz1; ++iz) {
                const Position3D center = cellCenter({ix, iy, iz});
                if (output_map_.isInBounds(center) && output_map_.atVoxel(center) == types::VoxelOccupancy::Unmapped) {
                    return true;
                }
            }
        }
    }
    return false;
}

// Collapses a start-to-target grid-cell route (cells[0] == start) into
// maximal straight-line waypoints (each still an exact grid cell center) -
// every underlying step is already axis-aligned, so "same direction" is
// just "same offset twice in a row", no geometry involved. `cells.size() >=
// 2` is required (a route always has at least one real step beyond start).
std::vector<Position3D> SimpleFrontierMappingAlgorithmImpl::mergeIntoWaypoints(
        const std::vector<std::array<long, 3>>& cells) const {
    std::vector<Position3D> waypoints;
    std::array<long, 3> last_offset{cells[1][0] - cells[0][0], cells[1][1] - cells[0][1], cells[1][2] - cells[0][2]};
    for (std::size_t i = 2; i < cells.size(); ++i) {
        const std::array<long, 3> offset{cells[i][0] - cells[i - 1][0], cells[i][1] - cells[i - 1][1],
                                        cells[i][2] - cells[i - 1][2]};
        if (offset != last_offset) {
            waypoints.push_back(cellCenter(cells[i - 1]));
            last_offset = offset;
        }
    }
    waypoints.push_back(cellCenter(cells.back()));
    return waypoints;
}

void SimpleFrontierMappingAlgorithmImpl::growFrontier(const Position3D& from) {
    if (known_safe_cells_.empty()) {
        // Bootstrap: the drone's own starting cell must already be safe
        // (it's sitting there), so seed expansion from it directly instead
        // of waiting to discover it as some other cell's neighbor.
        const auto start_index = cellIndex(from);
        known_safe_cells_.insert(start_index);
        unexpanded_safe_cells_.push_back(start_index);
    }

    // See isPositionSafe's header comment: a hazard already within the
    // drone's own safety margin at its actual current position (`from`)
    // isn't a new risk, so the frontier is allowed to grow past it too.
    const auto exempt = nearbyNonEmptyCells(from);

    static constexpr std::array<std::array<long, 3>, 6> kOffsets{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    }};

    // Loop until either a candidate exists or a fixed point is reached
    // (nothing currently promotable) - see this method's header comment for
    // why this preserves the "found or fully exhausted" guarantee the old
    // single-pass BFS had.
    while (frontier_candidates_.empty()) {
        // 1. Fully drain unexpanded_safe_cells_: every not-yet-safe
        // neighbor of a known-safe cell becomes a pending candidate to
        // recheck below (harmless if already pending or already safe).
        while (!unexpanded_safe_cells_.empty()) {
            const auto current = unexpanded_safe_cells_.back();
            unexpanded_safe_cells_.pop_back();
            for (const auto& offset : kOffsets) {
                const std::array<long, 3> neighbor{current[0] + offset[0], current[1] + offset[1],
                                                   current[2] + offset[2]};
                if (!known_safe_cells_.contains(neighbor)) {
                    pending_unsafe_neighbors_.insert(neighbor);
                }
            }
        }

        // 2. Recheck every pending cell - promote any that are now safe.
        bool promoted_any = false;
        for (auto it = pending_unsafe_neighbors_.begin(); it != pending_unsafe_neighbors_.end();) {
            const Position3D center = cellCenter(*it);
            // isPositionSafe itself decides whether to cache into
            // known_safe_cells_ (only when genuinely safe, never when only
            // safe thanks to `exempt` - see its header comment) - no
            // redundant insert here.
            if (output_map_.isInBounds(center) && isPositionSafe(center, exempt)) {
                unexpanded_safe_cells_.push_back(*it);
                if (!scanned_from_.contains(*it) && bordersUnmappedFrontier(*it) && hasEnoughUnmappedNearby(center)) {
                    frontier_candidates_.insert(*it);
                }
                it = pending_unsafe_neighbors_.erase(it);
                promoted_any = true;
            } else {
                ++it;
            }
        }
        if (!promoted_any) {
            break; // fixed point: nothing left to discover right now.
        }
    }
}

std::optional<std::array<long, 3>> SimpleFrontierMappingAlgorithmImpl::pickNearestCandidate(const Position3D& from) {
    std::optional<std::array<long, 3>> best;
    double best_dist_sq = 0.0;
    std::vector<std::array<long, 3>> stale;

    for (const auto& candidate : frontier_candidates_) {
        const Position3D center = cellCenter(candidate);
        if (scanned_from_.contains(candidate) || !bordersUnmappedFrontier(candidate)
            || !hasEnoughUnmappedNearby(center)) {
            stale.push_back(candidate); // monotonic - never becomes eligible again, safe to drop.
            continue;
        }
        const double dx = (center.x - from.x).force_numerical_value_in(cm);
        const double dy = (center.y - from.y).force_numerical_value_in(cm);
        const double dz = (center.z - from.z).force_numerical_value_in(cm);
        const double dist_sq = dx * dx + dy * dy + dz * dz;
        if (!best.has_value() || dist_sq < best_dist_sq) {
            best = candidate;
            best_dist_sq = dist_sq;
        }
    }
    for (const auto& s : stale) {
        frontier_candidates_.erase(s);
    }
    return best;
}

std::optional<std::array<long, 3>> SimpleFrontierMappingAlgorithmImpl::findMoppedUpCandidate(
        const Position3D& from) const {
    std::optional<std::array<long, 3>> best;
    double best_dist_sq = 0.0;
    for (const auto& cell : known_safe_cells_) {
        if (scanned_from_.contains(cell) || !bordersUnmappedFrontier(cell)) {
            continue;
        }
        const Position3D center = cellCenter(cell);
        const double dx = (center.x - from.x).force_numerical_value_in(cm);
        const double dy = (center.y - from.y).force_numerical_value_in(cm);
        const double dz = (center.z - from.z).force_numerical_value_in(cm);
        const double dist_sq = dx * dx + dy * dy + dz * dz;
        if (!best.has_value() || dist_sq < best_dist_sq) {
            best = cell;
            best_dist_sq = dist_sq;
        }
    }
    return best;
}

std::optional<std::vector<Position3D>> SimpleFrontierMappingAlgorithmImpl::routeTo(
        const Position3D& from, const std::array<long, 3>& target) const {
    static constexpr std::array<std::array<long, 3>, 6> kOffsets{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    }};

    const auto start_index = cellIndex(from);
    std::set<std::array<long, 3>> visited{start_index};
    std::map<std::array<long, 3>, std::array<long, 3>> parent;
    std::deque<std::array<long, 3>> queue{start_index};
    bool found = (start_index == target);

    while (!queue.empty() && !found) {
        const auto current = queue.front();
        queue.pop_front();
        for (const auto& offset : kOffsets) {
            const std::array<long, 3> neighbor{current[0] + offset[0], current[1] + offset[1], current[2] + offset[2]};
            if (visited.contains(neighbor) || !known_safe_cells_.contains(neighbor)) {
                continue;
            }
            visited.insert(neighbor);
            parent[neighbor] = current;
            if (neighbor == target) {
                found = true;
                break;
            }
            queue.push_back(neighbor);
        }
    }
    if (!found) {
        return std::nullopt; // not expected - known_safe_cells_ is one connected component by construction.
    }

    std::vector<std::array<long, 3>> cells{target};
    for (auto at = target; at != start_index;) {
        at = parent.at(at);
        cells.push_back(at);
    }
    std::reverse(cells.begin(), cells.end()); // cells[0] == start_index
    if (cells.size() < 2) {
        return std::vector<Position3D>{cellCenter(target)}; // start_index == target (shouldn't normally happen).
    }
    return mergeIntoWaypoints(cells);
}

std::optional<std::vector<Position3D>> SimpleFrontierMappingAlgorithmImpl::findFrontierPath(
        const Position3D& from) {
    // Prune-then-grow, in that order: pickNearestCandidate must run first to
    // drop any stale entries (e.g. the target just swept and marked
    // scanned_from_) before asking "is frontier_candidates_ actually empty"
    // - growFrontier's own loop guard checks exactly that emptiness to
    // decide whether more expansion is needed, so a stale-but-still-present
    // entry would otherwise make it (wrongly) skip expanding further this
    // call, even though nothing valid remains. If growFrontier still leaves
    // frontier_candidates_ empty after a fresh attempt, that's a genuine
    // fixed point - nothing left to discover right now.
    for (;;) {
        if (const auto target = pickNearestCandidate(from); target.has_value()) {
            return routeTo(from, *target);
        }
        growFrontier(from);
        if (frontier_candidates_.empty()) {
            // The eligible frontier is genuinely exhausted - known_safe_cells_
            // is now fully expanded, so try the relaxed mop-up pass (see its
            // own comment) before concluding nothing reachable remains.
            if (const auto target = findMoppedUpCandidate(from); target.has_value()) {
                return routeTo(from, *target);
            }
            return std::nullopt;
        }
    }
}

types::MappingStepCommand SimpleFrontierMappingAlgorithmImpl::beginSweepAndPopFirst() {
    scan_queue_ = scan_directions_;
    const Orientation direction = scan_queue_.back();
    scan_queue_.pop_back();
    return scanCommand(direction);
}

// TEMP (debugging aid, not part of the design - mirrors
// MappingAlgorithmImpl::dumpDebugSnapshot): writes the current output_map_
// state as a numbered .npy snapshot plus an index.jsonl entry, a no-op
// unless MAPPING_DEBUG_SNAPSHOTS names a directory. Lets
// scripts/snapshots_to_viewer.py render a step-by-step GUI of a run.
void SimpleFrontierMappingAlgorithmImpl::dumpDebugSnapshot(std::size_t step_index,
                                                           const Position3D& drone_pos) const {
    const char* const dir = std::getenv("MAPPING_DEBUG_SNAPSHOTS");
    if (dir == nullptr) {
        return;
    }
    std::filesystem::create_directories(dir);

    const auto& config = output_map_.getMapConfig();
    const auto& b = config.boundaries;
    const double res = config.resolution.force_numerical_value_in(cm);
    const double ox = config.offset.x.force_numerical_value_in(cm);
    const double oy = config.offset.y.force_numerical_value_in(cm);
    const double oz = config.offset.z.force_numerical_value_in(cm);

    const auto sx = static_cast<std::size_t>(std::ceil(
        (b.max_x.force_numerical_value_in(cm) - b.min_x.force_numerical_value_in(cm)) / res));
    const auto sy = static_cast<std::size_t>(std::ceil(
        (b.max_y.force_numerical_value_in(cm) - b.min_y.force_numerical_value_in(cm)) / res));
    const auto sz = static_cast<std::size_t>(std::ceil(
        (b.max_height.force_numerical_value_in(cm) - b.min_height.force_numerical_value_in(cm)) / res));

    std::vector<std::uint8_t> data(sx * sy * sz);
    std::size_t i = 0;
    for (std::size_t x = 0; x < sx; ++x) {
        for (std::size_t y = 0; y < sy; ++y) {
            for (std::size_t z = 0; z < sz; ++z) {
                const Position3D pos{
                    (ox + static_cast<double>(x) * res) * x_extent[cm],
                    (oy + static_cast<double>(y) * res) * y_extent[cm],
                    (oz + static_cast<double>(z) * res) * z_extent[cm],
                };
                data[i++] = static_cast<std::uint8_t>(static_cast<std::int8_t>(output_map_.atVoxel(pos)));
            }
        }
    }

    std::ostringstream name_stream;
    name_stream << "snap_" << std::setfill('0') << std::setw(5) << snapshot_counter_ << ".npy";
    const std::string filename = name_stream.str();
    writeNpyU1(std::filesystem::path(dir) / filename, sx, sy, sz, data);

    std::ostringstream index_line;
    index_line << "{\"step\":" << step_index << ",\"pos\":" << jsonPos(drone_pos)
               << ",\"file\":\"" << filename << "\""
               << ",\"map_offset\":[" << ox << "," << oy << "," << oz << "]"
               << ",\"map_resolution\":" << res
               << ",\"drone_radius_cm\":" << drone_config_.radius.force_numerical_value_in(cm) << "}";
    std::ofstream index_out(std::filesystem::path(dir) / "index.jsonl", std::ios::app);
    index_out << index_line.str() << "\n";

    ++snapshot_counter_;
}

types::MappingStepCommand SimpleFrontierMappingAlgorithmImpl::nextStep(const types::DroneState& state,
                                                                       const types::LidarScanResult* latest_scan) {
    // DroneControlImpl always passes nullptr - all belief comes from
    // output_map_, already updated with the latest scan by the time
    // nextStep is called again.
    (void)latest_scan;

    dumpDebugSnapshot(state.step_index, state.position);

    // Detects a movement DroneControlImpl couldn't actually execute (belief
    // and real physics can structurally disagree - see DroneControlImpl's
    // own comment on treating a rejected movement as a recoverable no-op,
    // not mission-fatal): unlike MappingAlgorithmImpl, this class recomputes
    // its next command fresh from the live position every call rather than
    // queuing several ahead, so a naive retry would recompute the exact
    // same command from the exact same (unchanged) position and fail
    // identically forever. If the last command we issued was an
    // advance/elevate expected to change position, but `state.position`
    // came back unchanged, abandon the current route the same way the
    // existing defensive fallback below does, so the next call scans first
    // and picks a fresh target instead of repeating the same failing move.
    if (last_movement_from_.has_value()) {
        const bool moved = (std::abs((state.position.x - last_movement_from_->x).force_numerical_value_in(cm)) > 1e-6)
            || (std::abs((state.position.y - last_movement_from_->y).force_numerical_value_in(cm)) > 1e-6)
            || (std::abs((state.position.z - last_movement_from_->z).force_numerical_value_in(cm)) > 1e-6);
        last_movement_from_.reset();
        if (!moved) {
            current_path_.clear();
            path_index_ = 0;
            return beginSweepAndPopFirst();
        }
    }

    if (!scan_queue_.empty()) {
        const Orientation direction = scan_queue_.back();
        scan_queue_.pop_back();
        return scanCommand(direction);
    }

    // Skip any waypoints already reached - cheap bookkeeping, bounded by
    // the (short) route length, not a search.
    while (path_index_ < current_path_.size()) {
        const Position3D& waypoint = current_path_[path_index_];
        const double dx = (waypoint.x - state.position.x).force_numerical_value_in(cm);
        const double dy = (waypoint.y - state.position.y).force_numerical_value_in(cm);
        const double dz = (waypoint.z - state.position.z).force_numerical_value_in(cm);
        if (std::abs(dx) < kEpsilonCm && std::abs(dy) < kEpsilonCm && std::abs(dz) < kEpsilonCm) {
            ++path_index_;
            continue;
        }

        // Not yet there - close the horizontal gap first (via the drone's
        // actual bearing to the waypoint, not an assumed cardinal direction
        // - see class header for why the remaining delta isn't always
        // purely single-axis), then the vertical gap, exactly like
        // MappingAlgorithmImpl's planLeg/GreedyMappingAlgorithmImpl already
        // do. Every planned chunk is validated with isPathSafe before being
        // emitted, since findFrontierPath only certified grid-cell centers,
        // not the continuous line an off-grid-center drone actually travels.
        //
        // See isPositionSafe's header comment: a hazard already within the
        // drone's own safety margin at its actual current position isn't a
        // new risk. Computed once from the drone's real live position here,
        // not per chunk, since a chunk's predicted target is still
        // hypothetical until it actually passes this check.
        const auto exempt = nearbyNonEmptyCells(state.position);
        const double horizontal_dist_cm = std::sqrt(dx * dx + dy * dy);
        const double max_rotate_deg = drone_config_.max_rotate.force_numerical_value_in(deg);
        const double max_advance_cm = drone_config_.max_advance.force_numerical_value_in(cm);
        const double max_elevate_cm = drone_config_.max_elevate.force_numerical_value_in(cm);

        if (horizontal_dist_cm < kEpsilonCm) {
            const double elevate_cm = std::clamp(dz, -max_elevate_cm, max_elevate_cm);
            const Position3D target{state.position.x, state.position.y,
                                    state.position.z + elevate_cm * z_extent[cm]};
            if (isPathSafe(state.position, target, exempt)) {
                last_movement_from_ = state.position;
                return elevateCommand(elevate_cm);
            }
        } else {
            const Orientation desired_heading = bearingTo(state.position, waypoint);
            const double delta_deg = normalizeDeg(desired_heading.horizontal.force_numerical_value_in(deg)
                - state.heading.horizontal.force_numerical_value_in(deg));
            if (std::abs(delta_deg) > kEpsilonDeg) {
                return rotateCommand(std::clamp(delta_deg, -max_rotate_deg, max_rotate_deg));
            }
            const double advance_cm = std::min(horizontal_dist_cm, max_advance_cm);
            // Mirrors MockMovement::advance()'s own destination formula, so
            // the predicted target used for validation is bit-identical to
            // what will actually be executed.
            const double cos_h = si::cos(state.heading.horizontal).force_numerical_value_in(mp::one);
            const double sin_h = si::sin(state.heading.horizontal).force_numerical_value_in(mp::one);
            const Position3D target{
                state.position.x + advance_cm * cos_h * x_extent[cm],
                state.position.y + advance_cm * sin_h * y_extent[cm],
                state.position.z,
            };
            if (isPathSafe(state.position, target, exempt)) {
                last_movement_from_ = state.position;
                return advanceCommand(advance_cm);
            }
        }

        // Defensive fallback (expected rare - see class header): the
        // planned leg turned out unsafe, most likely because the belief map
        // changed between findFrontierPath's BFS read and this live check.
        // Drop the route and sweep in place directly, rather than
        // re-searching within this same call: state.position and
        // output_map_ are both unchanged since findFrontierPath last ran,
        // so an immediate retry would deterministically rediscover and
        // re-fail this exact same target - a scan first actually teaches
        // the belief map something before the next real retry, instead of
        // risking unbounded recursion for no benefit.
        current_path_.clear();
        path_index_ = 0;
        return beginSweepAndPopFirst();
    }

    if (!current_path_.empty()) {
        // Just arrived at the chosen frontier cell - sweep it.
        current_path_.clear();
        path_index_ = 0;
        scanned_from_.insert(cellIndex(state.position));
        return beginSweepAndPopFirst();
    }

    // No route in progress - look for a new frontier target.
    if (auto path = findFrontierPath(state.position); path.has_value()) {
        current_path_ = std::move(*path);
        path_index_ = 0;
        return nextStep(state, latest_scan); // re-enter once with the fresh path set; never recurses again.
    }

    // Nothing reachable is eligible. Sweep here first if this cell hasn't
    // been swept yet (mission start, or boxed in) - otherwise genuinely done.
    if (!scanned_from_.contains(cellIndex(state.position))) {
        scanned_from_.insert(cellIndex(state.position));
        return beginSweepAndPopFirst();
    }
    return terminalCommand(anyUnmappedVoxelRemains());
}

} // namespace drone_mapper
