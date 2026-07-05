#include <drone_mapper/MappingAlgorithmImpl.h>
#include <drone_mapper/IMap3D.h>

#include <mp-units/systems/si/math.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace drone_mapper {

namespace {

// Normalizes an angle in degrees to (-180, 180].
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

// Fixed altitude bands for the scan-in-place sweep - see buildScanDirections.
constexpr std::array<double, 3> kEquatorialBandsDeg{-45.0, 0.0, 45.0};

// Writes a minimal, valid .npy file (version 1.0, single unsigned byte per
// element, C order) - debug-only, used solely by dumpDebugSnapshot.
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

} // namespace

MappingAlgorithmImpl::MappingAlgorithmImpl(const types::MissionConfigData& mission_config,
                                           const types::LidarConfigData& lidar_config,
                                           const types::DroneConfigData& drone_config,
                                           const IMap3D& output_map)
    : IMappingAlgorithm(mission_config, lidar_config, drone_config, output_map),
      scan_directions_(buildScanDirections()) {}

// Caps the horizontal direction count so a fine output resolution combined
// with a long lidar range can't blow the scan-in-place sweep up into
// hundreds of scan commands per stop - see the resolution-driven spacing
// comment below for why that combination would otherwise demand it.
constexpr std::size_t kMaxHorizontalDirections = 360; // 1-degree spacing floor.

// Sizes the scan-in-place sweep so adjacent scan directions leave no gap
// wider than one output voxel at the lidar's own farthest reach, using
// whichever of two independent requirements is tighter:
//
// 1. FOV overlap at z_min (near field): the outermost beam ring's angular
// half-width (same si::atan2 pattern as MockLidar's horizontal_delta/
// altitude_delta) determines how many horizontal directions are needed per
// altitude band so adjacent scan cones overlap rather than leave gaps right
// next to the drone.
//
// 2. Resolution coverage at z_max (far field): beams from a single scan
// point diverge with distance, so a fixed direction count that overlaps
// fine at z_min can still leave gaps many voxels wide by z_max. Requiring
// adjacent directions to be no more than atan2(resolution, z_max) apart
// guarantees no gap wider than one output voxel even at the farthest point
// ever scanned - see algorithm.md's "scan grain" note for the full
// reasoning (this is what lets Unmapped-treated-as-obstacle stop
// misclassifying genuinely-empty space as fine output resolution creates
// more such far-field gaps).
std::vector<Orientation> MappingAlgorithmImpl::buildScanDirections() const {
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

    const auto horizontalCountFor = [](double spacing) -> std::size_t {
        if (spacing <= 0.0) {
            return kMaxHorizontalDirections;
        }
        return std::clamp<std::size_t>(static_cast<std::size_t>(std::max(1.0, std::ceil(360.0 / spacing))), 1,
                                       kMaxHorizontalDirections);
    };

    const auto ringDirections = [](std::size_t horizontal_count) {
        std::vector<Orientation> result;
        result.reserve(kEquatorialBandsDeg.size() * horizontal_count);
        for (const double altitude_deg : kEquatorialBandsDeg) {
            for (std::size_t i = 0; i < horizontal_count; ++i) {
                const double horizontal_deg =
                    360.0 * static_cast<double>(i) / static_cast<double>(horizontal_count);
                result.push_back(Orientation{
                    horizontal_deg * horizontal_angle[deg],
                    altitude_deg * altitude_angle[deg],
                });
            }
        }
        return result;
    };

    std::vector<Orientation> directions = ringDirections(horizontalCountFor(spacing_deg));
    directions.push_back(Orientation{0.0 * horizontal_angle[deg], 90.0 * altitude_angle[deg]});
    directions.push_back(Orientation{0.0 * horizontal_angle[deg], -90.0 * altitude_angle[deg]});
    return directions;
}

// Single, strict safety authority - see the header comment for the full
// history of how this arrived at true continuous geometry, deliberately kept
// identical to MockMovement::checkPointCollision's real collision math.
bool MappingAlgorithmImpl::isPositionSafe(const Position3D& center,
                                          const std::map<std::array<long, 3>, double>& exempt) const {
    return !nearestUnsafeCell(center, exempt).has_value();
}

// True geometric sphere-vs-box proximity check against nearby cells not
// classified Empty and not forgiven by `exempt` - see the class header.
// `exempt` maps a cell index to the squared distance it was from the drone's
// live position when the exemption was granted (see nearbyNonEmptyCells); a
// sample is only forgiven if it is no *closer* to that cell than the drone
// already was (monotonic distance - see nearbyNonEmptyCells' header comment
// for why a plain "forgiven or not" set isn't enough on its own). Searches a
// bounded neighborhood (radius/resolution cells out, +1 for safety) using
// each candidate cell's own bounds (not just its center), clamping the
// drone's position into that box - the standard sphere-vs-AABB overlap test,
// same math the debug GUI's footprint rendering uses
// (scripts/snapshots_to_viewer.py) and MockMovement's own
// checkPointCollision (src/MockMovement.cpp).
std::optional<Position3D> MappingAlgorithmImpl::nearestUnsafeCell(
        const Position3D& center, const std::map<std::array<long, 3>, double>& exempt) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double check_r = drone_config_.radius.force_numerical_value_in(cm) + res_cm * 0.5;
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
                // atVoxel already returns OutOfBounds for a cell outside the
                // map, so this naturally treats "the sphere reaches past the
                // map edge" as unsafe too.
                if (output_map_.atVoxel(cell_center) == types::VoxelOccupancy::Empty) {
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
                    return cell_center;
                }
            }
        }
    }
    return std::nullopt;
}

// Collects every non-Empty cell within check_r of `center` (unlike
// nearestUnsafeCell, which stops at the first one) - used to build the
// per-call exemption set (see the class header's "self-adjacent hazard"
// note): a hazard already within the drone's own safety margin at its
// actual current position isn't a new risk, so it's exempted for this one
// decision (isPathSafe/findNextVantage), recomputed fresh from the live
// position every time - never cached, never permanent, so a genuinely new
// hazard elsewhere is still fully blocking, and moving far enough away
// re-exposes the drone to needing this same territory to be genuinely safe
// again.
std::map<std::array<long, 3>, double> MappingAlgorithmImpl::nearbyNonEmptyCells(const Position3D& center) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double check_r = drone_config_.radius.force_numerical_value_in(cm) + res_cm * 0.5;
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
                // Only PotentiallyOccupied is eligible for exemption - it's
                // the specific ambiguous case this exists for (a lidar beam
                // too close to measure precisely, see the class header's
                // "self-adjacent hazard" note). Occupied is confirmed ground
                // truth and must never be forgiven (or MockMovement's real
                // physics would reject the resulting movement outright);
                // Unmapped is genuinely unexplored, not a resolved
                // ambiguity, so it stays unsafe too.
                if (output_map_.atVoxel(cell_center) != types::VoxelOccupancy::PotentiallyOccupied) {
                    continue;
                }

                const double clamped_x = std::min(std::max(cx, x_min), x_max);
                const double clamped_y = std::min(std::max(cy, y_min), y_max);
                const double clamped_z = std::min(std::max(cz, z_min), z_max);
                const double dist_sq = (cx - clamped_x) * (cx - clamped_x)
                    + (cy - clamped_y) * (cy - clamped_y) + (cz - clamped_z) * (cz - clamped_z);
                if (dist_sq < check_r_sq) {
                    // Store the distance this cell was from `center` right
                    // now - the exemption only ever holds for samples that
                    // stay this far away or farther (see nearestUnsafeCell's
                    // monotonic check), never for creeping closer.
                    result.emplace(index, dist_sq);
                }
            }
        }
    }
    return result;
}

// Scoped fix for one specific candidacy blind spot - see the header comment
// and PLAN.md's Addendum 24. Mirrors nearestUnsafeCell's exact geometry
// (same check_r neighborhood, same sphere-vs-AABB clamp test) but asks a
// different question: does *any* Unmapped cell exist in range at all, rather
// than "what's the first non-Empty cell hit in raster scan order". Read-only
// exploration bookkeeping - never consulted by isPositionSafe/isPathSafe/
// planLeg, so it cannot affect either fatal invariant.
bool MappingAlgorithmImpl::hasUnmappedNearby(const Position3D& center) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double check_r = drone_config_.radius.force_numerical_value_in(cm) + res_cm * 0.5;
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
                const double x_min = ox + static_cast<double>(cix + dx) * res_cm;
                const double y_min = oy + static_cast<double>(ciy + dy) * res_cm;
                const double z_min = oz + static_cast<double>(ciz + dz) * res_cm;
                const double x_max = x_min + res_cm;
                const double y_max = y_min + res_cm;
                const double z_max = z_min + res_cm;

                const Position3D cell_center{
                    ((x_min + x_max) * 0.5) * x_extent[cm],
                    ((y_min + y_max) * 0.5) * y_extent[cm],
                    ((z_min + z_max) * 0.5) * z_extent[cm],
                };
                if (output_map_.atVoxel(cell_center) != types::VoxelOccupancy::Unmapped) {
                    continue;
                }

                const double clamped_x = std::min(std::max(cx, x_min), x_max);
                const double clamped_y = std::min(std::max(cy, y_min), y_max);
                const double clamped_z = std::min(std::max(cz, z_min), z_max);
                const double dist_sq = (cx - clamped_x) * (cx - clamped_x)
                    + (cy - clamped_y) * (cy - clamped_y) + (cz - clamped_z) * (cz - clamped_z);
                if (dist_sq < check_r_sq) {
                    return true;
                }
            }
        }
    }
    return false;
}

// Mirrors MockMovement::checkCollision: samples isPositionSafe along the
// straight line from start to end at resolution spacing.
bool MappingAlgorithmImpl::isPathSafe(const Position3D& start, const Position3D& end,
                                      const std::map<std::array<long, 3>, double>& exempt) const {
    const double dx_cm = (end.x - start.x).force_numerical_value_in(cm);
    const double dy_cm = (end.y - start.y).force_numerical_value_in(cm);
    const double dz_cm = (end.z - start.z).force_numerical_value_in(cm);
    const double total_cm = std::sqrt(dx_cm * dx_cm + dy_cm * dy_cm + dz_cm * dz_cm);

    if (total_cm < 1e-9) {
        return isPositionSafe(end, exempt);
    }

    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const auto samples = static_cast<long>(std::ceil(total_cm / res_cm));
    for (long i = 1; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const Position3D sample{
            start.x + t * dx_cm * x_extent[cm],
            start.y + t * dy_cm * y_extent[cm],
            start.z + t * dz_cm * z_extent[cm],
        };
        if (!isPositionSafe(sample, exempt)) {
            return false;
        }
    }
    return true;
}

Position3D MappingAlgorithmImpl::predictAdvance(const Position3D& pos, const Orientation& heading,
                                                PhysicalLength distance) const {
    const double dist_cm = distance.force_numerical_value_in(cm);
    const double cos_h = si::cos(heading.horizontal).force_numerical_value_in(mp::one);
    const double sin_h = si::sin(heading.horizontal).force_numerical_value_in(mp::one);
    return Position3D{
        pos.x + dist_cm * cos_h * x_extent[cm],
        pos.y + dist_cm * sin_h * y_extent[cm],
        pos.z,
    };
}

Position3D MappingAlgorithmImpl::predictElevate(const Position3D& pos, PhysicalLength distance) const {
    return Position3D{
        pos.x,
        pos.y,
        pos.z + distance.force_numerical_value_in(cm) * z_extent[cm],
    };
}

std::array<long, 3> MappingAlgorithmImpl::cellIndex(const Position3D& pos) const {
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

Position3D MappingAlgorithmImpl::cellCenter(const std::array<long, 3>& index) const {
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

// Pure prediction, no side effects. Rotates to face `target` horizontally,
// advances as far as isPathSafe allows (chunked by max_advance, stopping at
// the first unsafe chunk), then - only if the full horizontal gap closed -
// elevates toward target's height the same way. A partially-completed
// horizontal leg never attempts the vertical portion, since the drone isn't
// at the target's (x, y) yet. This is the SOLE command factory (see header
// comment) - always live-safety-checked now that the confirmed-network
// shortcut that used to skip it is gone.
MappingAlgorithmImpl::LegPlan MappingAlgorithmImpl::planLeg(const Position3D& start,
                                                             const Orientation& start_heading,
                                                             const Position3D& target) const {
    LegPlan plan;
    plan.end_position = start;
    plan.end_heading = start_heading;

    // A hazard already within the drone's own safety margin at its actual
    // current position (`start`) isn't a new risk - see the class header's
    // "self-adjacent hazard" note and nearbyNonEmptyCells' own comment.
    // Computed once from `start` (the drone's real live position when this
    // leg begins), not recomputed per chunk as `current` advances, since a
    // chunk's predicted position is still hypothetical until it actually
    // passes this check.
    const auto exempt = nearbyNonEmptyCells(start);

    const double max_rot_deg = drone_config_.max_rotate.force_numerical_value_in(deg);
    const double max_advance_cm = drone_config_.max_advance.force_numerical_value_in(cm);
    const double max_elevate_cm = drone_config_.max_elevate.force_numerical_value_in(cm);

    const double dx_cm = (target.x - start.x).force_numerical_value_in(cm);
    const double dy_cm = (target.y - start.y).force_numerical_value_in(cm);
    const double dz_cm = (target.z - start.z).force_numerical_value_in(cm);
    const double horizontal_dist_cm = std::sqrt(dx_cm * dx_cm + dy_cm * dy_cm);

    Position3D current = start;
    Orientation heading = start_heading;

    if (horizontal_dist_cm > 1e-6) {
        // MockMovement::rotate() never normalizes - it just keeps adding to
        // the real heading forever (current.horizontal + signed_angle, no
        // modulo), so over a long mission the real heading can be a large
        // raw angle. si::cos/sin evaluated on that large raw value can
        // differ in its last bits from the same evaluated on a renormalized
        // (-180, 180] reconstruction - exactly the kind of floating-point
        // divergence the mirrored-math prediction exists to avoid. delta_deg
        // is normalized only to pick the *shortest* rotation path; the
        // heading itself accumulates via plain quantity addition, bit-for-bit
        // matching what MockMovement::rotate() will really do.
        const HorizontalAngle desired{si::atan2(dy_cm * cm, dx_cm * cm)};
        const double current_deg = normalizeDeg(heading.horizontal.force_numerical_value_in(deg));
        const double delta_deg = normalizeDeg(desired.force_numerical_value_in(deg) - current_deg);

        for (double remaining = delta_deg; std::abs(remaining) > 1e-9;) {
            const double step = std::clamp(remaining, -max_rot_deg, max_rot_deg);
            plan.commands.push_back(rotateCommand(step));
            heading = Orientation{heading.horizontal + step * horizontal_angle[deg], heading.altitude};
            remaining -= step;
        }

        double remaining_horizontal = horizontal_dist_cm;
        while (remaining_horizontal > 1e-6) {
            const double chunk = std::min(remaining_horizontal, max_advance_cm);
            const Position3D predicted = predictAdvance(current, heading, chunk * cm);
            if (!isPathSafe(current, predicted, exempt)) {
                break;
            }
            plan.commands.push_back(advanceCommand(chunk));
            plan.achieved_distance_cm += chunk;
            plan.made_progress = true;
            current = predicted;
            remaining_horizontal -= chunk;
        }

        if (remaining_horizontal > 1e-6) {
            // Didn't close the full horizontal gap - stop here, don't
            // attempt the vertical portion (wrong x, y for it to mean
            // anything), and drop any queued rotate-only prefix if no
            // advance at all succeeded (rotation alone isn't "progress").
            if (!plan.made_progress) {
                plan.commands.clear();
            }
            plan.end_position = current;
            plan.end_heading = heading;
            return plan;
        }
    }

    if (std::abs(dz_cm) > 1e-6) {
        const double sign = dz_cm > 0.0 ? 1.0 : -1.0;
        double remaining_abs = std::abs(dz_cm);
        while (remaining_abs > 1e-6) {
            const double chunk = std::min(remaining_abs, max_elevate_cm);
            const Position3D predicted = predictElevate(current, sign * chunk * cm);
            if (!isPathSafe(current, predicted, exempt)) {
                break;
            }
            plan.commands.push_back(elevateCommand(sign * chunk));
            plan.achieved_distance_cm += chunk;
            plan.made_progress = true;
            current = predicted;
            remaining_abs -= chunk;
        }
        if (remaining_abs > 1e-6) {
            plan.end_position = current;
            plan.end_heading = heading;
            return plan;
        }
    }

    plan.end_position = current;
    plan.end_heading = heading;
    plan.reached_target = true;
    return plan;
}

// Merges consecutive same-direction steps into single maximal straight-line
// waypoints - a new waypoint only where the direction changes, so a long
// straight run through safe space collapses to its two endpoints instead of
// one waypoint per grid cell.
std::vector<MappingAlgorithmImpl::Waypoint> MappingAlgorithmImpl::collapseToMaximalWaypoints(
    const std::vector<PathStep>& raw_path) const {
    std::vector<Waypoint> waypoints;
    if (raw_path.empty()) {
        return waypoints;
    }
    if (raw_path.size() == 1) {
        waypoints.push_back(Waypoint{cellCenter(raw_path.front().index)});
        return waypoints;
    }

    const auto dirOf = [](const std::array<long, 3>& a, const std::array<long, 3>& b) {
        return std::array<long, 3>{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    };

    std::array<long, 3> current_dir = dirOf(raw_path[0].index, raw_path[1].index);
    for (std::size_t i = 2; i < raw_path.size(); ++i) {
        const auto dir = dirOf(raw_path[i - 1].index, raw_path[i].index);
        if (!(dir == current_dir)) {
            waypoints.push_back(Waypoint{cellCenter(raw_path[i - 1].index)});
            current_dir = dir;
        }
    }
    waypoints.push_back(Waypoint{cellCenter(raw_path.back().index)});
    return waypoints;
}

// Counts Unmapped cells within lidar range of `from`, bounded by the output
// map's own bounds - see header comment. Deliberately not occlusion-aware:
// a cheap count, not a raycast, to keep vantage selection simple.
//
// Visits cells in expanding Chebyshev shells outward from `from` (shell
// surfaces only, never a full cube re-scan per shell) rather than a single
// corner-to-corner raster pass. This matters: for a fine output resolution
// combined with a long lidar range, the full cube can be tens of thousands
// of cells, and the common case (a candidate near plenty of Unmapped
// territory) should hit kMinUnmappedForVantage within the first shell or
// two - a raster pass starting at the far corner gets no benefit from the
// early-exit at all. Worst case (a genuinely low-yield candidate, needing
// the full volume to conclude "fewer than K") is unchanged in
// complexity, just reorganized.
long MappingAlgorithmImpl::countUnmappedWithinRange(const Position3D& from) const {
    const auto& config = output_map_.getMapConfig();
    const double res_cm = config.resolution.force_numerical_value_in(cm);
    const double range_cm = lidar_config_.z_max.force_numerical_value_in(cm);
    const double range_sq = range_cm * range_cm;
    const auto cells_out = static_cast<long>(std::ceil(range_cm / res_cm));
    const auto center_index = cellIndex(from);

    long count = 0;
    const auto checkCell = [&](long dx, long dy, long dz) {
        const std::array<long, 3> index{center_index[0] + dx, center_index[1] + dy, center_index[2] + dz};
        const Position3D center = cellCenter(index);
        if (!output_map_.isInBounds(center)) {
            return;
        }
        const double ddx = (center.x - from.x).force_numerical_value_in(cm);
        const double ddy = (center.y - from.y).force_numerical_value_in(cm);
        const double ddz = (center.z - from.z).force_numerical_value_in(cm);
        if (ddx * ddx + ddy * ddy + ddz * ddz > range_sq) {
            return;
        }
        if (output_map_.atVoxel(center) == types::VoxelOccupancy::Unmapped) {
            ++count;
        }
    };

    checkCell(0, 0, 0);
    for (long r = 1; r <= cells_out && count < kMinUnmappedForVantage; ++r) {
        // Top and bottom faces (dz = ±r) - the full (2r+1)x(2r+1) square.
        for (long dx = -r; dx <= r && count < kMinUnmappedForVantage; ++dx) {
            for (long dy = -r; dy <= r && count < kMinUnmappedForVantage; ++dy) {
                checkCell(dx, dy, -r);
                if (count < kMinUnmappedForVantage) {
                    checkCell(dx, dy, r);
                }
            }
        }
        // Remaining side faces (dz strictly between -r and r): dx = ±r
        // (full dy range), then dy = ±r (dx narrowed to avoid re-visiting
        // the edges already covered by the dx = ±r faces).
        for (long dz = -r + 1; dz <= r - 1 && count < kMinUnmappedForVantage; ++dz) {
            for (long dy = -r; dy <= r && count < kMinUnmappedForVantage; ++dy) {
                checkCell(-r, dy, dz);
                if (count < kMinUnmappedForVantage) {
                    checkCell(r, dy, dz);
                }
            }
            for (long dx = -r + 1; dx <= r - 1 && count < kMinUnmappedForVantage; ++dx) {
                checkCell(dx, -r, dz);
                if (count < kMinUnmappedForVantage) {
                    checkCell(dx, r, dz);
                }
            }
        }
    }
    return count;
}

// BFS over the safe graph - see header comment for the full design. Returns
// the route (collapsed to maximal waypoints) to the best eligible candidate,
// or std::nullopt if none is reachable.
std::optional<std::vector<MappingAlgorithmImpl::Waypoint>> MappingAlgorithmImpl::findNextVantage(
    const Position3D& from, const Orientation& heading) const {
    static constexpr std::array<std::array<long, 3>, 6> kOffsets{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    }};

    const auto start_index = cellIndex(from);
    std::set<std::array<long, 3>> visited{start_index};
    std::deque<std::array<long, 3>> queue{start_index};
    std::map<std::array<long, 3>, std::array<long, 3>> parent;
    std::map<std::array<long, 3>, std::size_t> dist{{start_index, 0}};
    // Safe cells at the frontier of the safe region, keyed by BFS distance
    // (in cells) from `from` - candidate vantages before eligibility/cost
    // filtering. A cell qualifies when at least one neighbor is unsafe
    // specifically because of still-Unmapped territory (not a real
    // obstacle) - see the isPositionSafe/nearestUnsafeCell check below. Note
    // this can NEVER be "a safe cell directly adjacent to an Unmapped cell":
    // isPositionSafe requires a check_r buffer, so the safe region always
    // ends strictly inside the known-Empty region, one check_r short of any
    // Unmapped cell - candidates are found by asking *why* a neighbor is
    // unsafe, not by looking at the neighbor's own raw occupancy. The
    // drone's own starting cell is deliberately excluded: "routing to
    // yourself" is never meaningful (see nextStep's separate bootstrap/
    // boxed-in handling for that case).
    std::map<std::array<long, 3>, std::size_t> candidate_dist;

    // See planLeg's identical use and nearbyNonEmptyCells' own comment: a
    // hazard already within the drone's own safety margin at its actual
    // live position (`from`) isn't a new risk, so the safe graph is allowed
    // to grow past it too - otherwise the BFS could never even leave a
    // resting spot sitting next to one of these (see the class header).
    // Deliberately NOT merged into known_safe_cells_ below: this exemption
    // is only valid relative to `from`, not a permanent property of the
    // cell, so it must be re-derived fresh on every call.
    const auto exempt = nearbyNonEmptyCells(from);

    while (!queue.empty()) {
        const auto current = queue.front();
        queue.pop_front();
        const std::size_t current_dist = dist.at(current);

        for (const auto& offset : kOffsets) {
            const std::array<long, 3> neighbor{
                current[0] + offset[0], current[1] + offset[1], current[2] + offset[2]};
            const Position3D neighbor_center = cellCenter(neighbor);
            if (!output_map_.isInBounds(neighbor_center)) {
                continue;
            }
            if (visited.contains(neighbor)) {
                continue;
            }
            visited.insert(neighbor);

            // See known_safe_cells_'s header comment: a cached hit skips
            // re-deriving the full neighborhood scan for a cell already
            // proven safe on a previous call.
            std::optional<Position3D> blocker;
            const bool cached_safe = known_safe_cells_.contains(neighbor);
            if (!cached_safe) {
                blocker = nearestUnsafeCell(neighbor_center);
            }
            // A blocker that's only in range because of a hazard already
            // tolerated at `from` isn't a real obstacle for growing the
            // safe graph from here - see `exempt`'s own comment above. Not
            // cached (see there for why): safe_via_exemption is deliberately
            // excluded from known_safe_cells_.
            const bool safe_via_exemption =
                !cached_safe && blocker.has_value() && !nearestUnsafeCell(neighbor_center, exempt).has_value();
            if (cached_safe || !blocker.has_value() || safe_via_exemption) {
                if (!cached_safe && !safe_via_exemption) {
                    known_safe_cells_.insert(neighbor);
                }
                parent[neighbor] = current;
                dist[neighbor] = current_dist + 1;
                queue.push_back(neighbor);
                continue;
            }

            // Unsafe neighbor. If it's unsafe because of still-Unmapped
            // territory, `current` is a candidate vantage: scanning from
            // around here is what would resolve that uncertainty and let
            // the safe graph grow past it. A real obstacle
            // (Occupied/PotentiallyOccupied) is a genuine dead end - never
            // a candidate.
            //
            // Scoped exception (see hasUnmappedNearby's header comment and
            // PLAN.md Addendum 24): if the blocker is OutOfBounds - which
            // near the mission's own height/edge boundary can be the
            // fixed-raster-order "first hit" even when real Unmapped
            // territory also sits in the same neighborhood - fall back to a
            // direct existence check instead of trusting that one blocker.
            // Deliberately NOT applied when the blocker is
            // Occupied/PotentiallyOccupied (a genuine obstacle stays a
            // non-candidate) - this keeps the loosening scoped to the one
            // diagnosed blind spot instead of reproducing the flooding
            // regression measured when candidacy was loosened unconditionally.
            if (!(current == start_index)) {
                const auto blocker_occ = output_map_.atVoxel(*blocker);
                bool is_candidate = blocker_occ == types::VoxelOccupancy::Unmapped;
                if (blocker_occ == types::VoxelOccupancy::OutOfBounds) {
                    const bool nearby = hasUnmappedNearby(neighbor_center);
                    if (!is_candidate && nearby) {
                        is_candidate = true;
                    }
                }
                if (is_candidate) {
                    candidate_dist.try_emplace(current, current_dist);
                }
            }
        }
    }

    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const double heading_deg = normalizeDeg(heading.horizontal.force_numerical_value_in(deg));

    std::optional<std::array<long, 3>> best;
    double best_cost = 0.0;
    for (const auto& [index, cell_dist] : candidate_dist) {
        if (scanned_from_.contains(index)) {
            continue;
        }
        const Position3D center = cellCenter(index);
        if (countUnmappedWithinRange(center) < kMinUnmappedForVantage) {
            continue;
        }

        const double path_cost_cm = static_cast<double>(cell_dist) * res_cm;
        const double dx = (center.x - from.x).force_numerical_value_in(cm);
        const double dy = (center.y - from.y).force_numerical_value_in(cm);
        double turn_deg = 0.0;
        if (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6) {
            const double bearing_deg = HorizontalAngle{si::atan2(dy * cm, dx * cm)}.force_numerical_value_in(deg);
            turn_deg = std::abs(normalizeDeg(bearing_deg - heading_deg));
        }
        const double cost = path_cost_cm + kZigzagTurnPenaltyCmPerDeg * turn_deg;

        if (!best.has_value() || cost < best_cost) {
            best = index;
            best_cost = cost;
        }
    }

    if (!best.has_value()) {
        return std::nullopt;
    }

    std::vector<PathStep> raw_path{PathStep{*best}};
    std::array<long, 3> walk = *best;
    while (!(walk == start_index)) {
        walk = parent.at(walk);
        raw_path.push_back(PathStep{walk});
    }
    std::reverse(raw_path.begin(), raw_path.end());
    return collapseToMaximalWaypoints(raw_path);
}

bool MappingAlgorithmImpl::anyUnmappedVoxelRemains() const {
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
                if (output_map_.isInBounds(center)
                    && output_map_.atVoxel(center) == types::VoxelOccupancy::Unmapped) {
                    return true;
                }
            }
        }
    }
    return false;
}

namespace {
std::string jsonPos(const Position3D& p) {
    std::ostringstream oss;
    oss.precision(17);
    oss << "[" << p.x.force_numerical_value_in(cm) << "," << p.y.force_numerical_value_in(cm)
        << "," << p.z.force_numerical_value_in(cm) << "]";
    return oss.str();
}
} // namespace

void MappingAlgorithmImpl::dumpDebugSnapshot(std::size_t step_index, const Position3D& drone_pos) const {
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

types::MappingStepCommand MappingAlgorithmImpl::nextStep(const types::DroneState& state,
                                                         const types::LidarScanResult* latest_scan) {
    (void)latest_scan;

    const auto here_index = cellIndex(state.position);
    dumpDebugSnapshot(state.step_index, state.position);

    // Detects a movement DroneControlImpl couldn't actually execute (belief
    // and real physics can structurally disagree - see DroneControlImpl's
    // own comment on treating a rejected movement as a recoverable no-op,
    // not mission-fatal): if the last command we issued was an
    // advance/elevate expected to change position, but `state.position`
    // came back unchanged, the queued rest of that leg is now stale
    // (computed assuming a position we never actually reached) - drop it
    // and let the normal candidate-selection path below replan fresh from
    // where the drone genuinely is.
    if (last_movement_from_.has_value()) {
        const bool moved = (std::abs((state.position.x - last_movement_from_->x).force_numerical_value_in(cm)) > 1e-6)
            || (std::abs((state.position.y - last_movement_from_->y).force_numerical_value_in(cm)) > 1e-6)
            || (std::abs((state.position.z - last_movement_from_->z).force_numerical_value_in(cm)) > 1e-6);
        if (!moved) {
            pending_commands_.clear();
            current_path_.reset();
            path_index_ = 0;
        }
        last_movement_from_.reset();
    }

    // Pops the next cone off scan_queue_ and emits it, marking here_index as
    // scanned_from_ once the sweep completes - the single sweep-stepping
    // path shared by "mid-sweep continuation", "arrived at a vantage" and
    // "bootstrap/boxed-in" (see below), all of which just fill scan_queue_
    // with scan_directions_ first via beginSweep().
    const auto popScanCone = [&]() {
        const Orientation scan_direction = scan_queue_[scan_index_];
        ++scan_index_;
        if (scan_index_ >= scan_queue_.size()) {
            scanned_from_.insert(here_index);
            scan_queue_.clear();
            scan_index_ = 0;
        }
        return types::MappingStepCommand{std::nullopt, scan_direction, types::AlgorithmStatus::Working};
    };
    const auto beginSweep = [&]() {
        scan_queue_ = scan_directions_;
        scan_index_ = 0;
    };

    // (1) Mid-sweep: emit the next cone.
    if (!scan_queue_.empty()) {
        return popScanCone();
    }

    // Records the position a just-issued advance/elevate command should move
    // the drone away from, so the next call can tell whether it actually
    // did (see the stale-plan check above). Rotate/Hover/scan-only commands
    // never change position, so they're not tracked.
    const auto markIfMovement = [&](const types::MappingStepCommand& cmd) {
        if (cmd.movement.has_value()
            && (cmd.movement->type == types::MovementCommandType::Advance
                || cmd.movement->type == types::MovementCommandType::Elevate)) {
            last_movement_from_ = state.position;
        }
        return cmd;
    };

    // (2) Mid-leg: emit the next queued movement command.
    if (!pending_commands_.empty()) {
        const auto command = pending_commands_.front();
        pending_commands_.pop_front();
        return markIfMovement(command);
    }

    // (3)+(4) Choose/follow a route to the next vantage.
    //
    // failed_vantage_targets is scoped to this single nextStep() call (not a
    // member - never persisted across steps) and exists purely for
    // performance: state.position, state.heading, scanned_from_ and the
    // belief map are all invariant across iterations of the guard loop below
    // (no scan or movement happens until this function returns), so
    // findNextVantage is a pure function of its two arguments here - calling
    // it twice for the same (from, heading) inside this loop is always
    // guaranteed to return the exact same route. That determinism means a
    // route that just failed (planLeg made no progress on it) will fail
    // identically forever if re-selected, so once a target has failed once
    // this call, re-discovering and re-attempting it again is pure wasted
    // work - short-circuit straight to the same terminal fallback the
    // iteration-guard exhaustion path below would eventually reach anyway
    // (see the waypoint_unsafe branch). This is what keeps a single "stuck"
    // step's cost bounded instead of burning up to kMaxInternalIterations
    // full findNextVantage searches (each an O(explored region) BFS) to
    // rediscover the identical dead end over and over.
    std::set<std::array<long, 3>> failed_vantage_targets;
    constexpr std::size_t kMaxInternalIterations = 4096; // defensive only; never expected to hit
    for (std::size_t guard = 0; guard < kMaxInternalIterations; ++guard) {
        // Advance path_index_ past any waypoints already reached.
        while (current_path_.has_value() && path_index_ < current_path_->size()) {
            const Position3D& waypoint = (*current_path_)[path_index_].position;
            const double dx_cm = (waypoint.x - state.position.x).force_numerical_value_in(cm);
            const double dy_cm = (waypoint.y - state.position.y).force_numerical_value_in(cm);
            const double dz_cm = (waypoint.z - state.position.z).force_numerical_value_in(cm);
            if (std::abs(dx_cm) < 1e-3 && std::abs(dy_cm) < 1e-3 && std::abs(dz_cm) < 1e-3) {
                ++path_index_;
            } else {
                break;
            }
        }

        if (current_path_.has_value() && path_index_ >= current_path_->size()) {
            // Arrived at the target vantage - sweep it directly, never
            // re-enter target selection for the same stop.
            current_path_.reset();
            path_index_ = 0;
            beginSweep();
            return popScanCone();
        }

        if (!current_path_.has_value()) {
            auto path = findNextVantage(state.position, state.heading);
            if (!path.has_value() || path->empty()) {
                if (!scanned_from_.contains(here_index)) {
                    // No reachable eligible vantage exists yet - either the
                    // very first step (nothing scanned at all) or the drone
                    // is boxed in by unscanned walls. Either way: scan in
                    // place to open things up rather than concluding done.
                    beginSweep();
                    return popScanCone();
                }
                return types::MappingStepCommand{
                    std::nullopt,
                    std::nullopt,
                    anyUnmappedVoxelRemains() ? types::AlgorithmStatus::FinishedWithUnmappableVoxels
                                              : types::AlgorithmStatus::Finished,
                };
            }
            const auto target_index = cellIndex(path->back().position);
            if (failed_vantage_targets.contains(target_index)) {
                // See failed_vantage_targets' declaration above: this exact
                // vantage already failed once this call with nothing that
                // could change the outcome in between, so it is guaranteed
                // to fail identically again - stop here instead of
                // re-attempting it.
                return types::MappingStepCommand{
                    std::nullopt,
                    std::nullopt,
                    anyUnmappedVoxelRemains() ? types::AlgorithmStatus::FinishedWithUnmappableVoxels
                                              : types::AlgorithmStatus::Finished,
                };
            }
            current_path_ = std::move(path);
            path_index_ = 0;
            continue;
        }

        const Waypoint& waypoint = (*current_path_)[path_index_];
        LegPlan plan = planLeg(state.position, state.heading, waypoint.position);
        if (plan.made_progress) {
            pending_commands_ = std::move(plan.commands);
            const auto command = pending_commands_.front();
            pending_commands_.pop_front();
            return markIfMovement(command);
        }

        // No progress possible - the belief map changed since this route
        // was chosen (shouldn't normally happen in this design, since
        // routes are only ever built through cells already proven safe;
        // defensive only). Drop the route and let the next loop iteration
        // re-search fresh from the current position.
        failed_vantage_targets.insert(cellIndex(current_path_->back().position));
        current_path_.reset();
        path_index_ = 0;
    }

    // Should never actually be reached (findNextVantage/anyUnmappedVoxelRemains
    // bound the loop above), but never hang if it somehow is.
    return types::MappingStepCommand{
        std::nullopt,
        std::nullopt,
        anyUnmappedVoxelRemains() ? types::AlgorithmStatus::FinishedWithUnmappableVoxels
                                  : types::AlgorithmStatus::Finished,
    };
}

} // namespace drone_mapper
