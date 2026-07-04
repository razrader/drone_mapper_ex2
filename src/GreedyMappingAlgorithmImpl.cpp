#include <drone_mapper/GreedyMappingAlgorithmImpl.h>
#include <drone_mapper/IMap3D.h>

#include <mp-units/systems/si/math.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <optional>
#include <set>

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

// Straight ahead relative to the drone's current heading - MockLidar combines
// this with the sensor heading internally (see MockLidar::scan).
types::MappingStepCommand scanAheadCommand() {
    return types::MappingStepCommand{
        std::nullopt,
        Orientation{0.0 * horizontal_angle[deg], 0.0 * altitude_angle[deg]},
        types::AlgorithmStatus::Working,
    };
}

constexpr double kEpsilonAdvanceCm = 1e-6;
constexpr double kEpsilonElevateCm = 1e-6;
constexpr double kEpsilonRotateDeg = 1e-6;

} // namespace

GreedyMappingAlgorithmImpl::GreedyMappingAlgorithmImpl(const types::MissionConfigData& mission_config,
                                                       const types::LidarConfigData& lidar_config,
                                                       const types::DroneConfigData& drone_config,
                                                       const IMap3D& output_map)
    : IMappingAlgorithm(mission_config, lidar_config, drone_config, output_map) {}

// Single safety authority - true continuous sphere-vs-AABB geometry
// (check_r = radius + resolution/2), identical math to MockMovement's own
// checkPointCollision (src/MockMovement.cpp) so belief and reality can never
// diverge. Deliberately duplicated rather than shared with
// MappingAlgorithmImpl.cpp - see header comment.
types::VoxelOccupancy GreedyMappingAlgorithmImpl::classifyBlockerNear(const Position3D& center) const {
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
                    return occ;
                }
            }
        }
    }
    return types::VoxelOccupancy::Empty;
}

bool GreedyMappingAlgorithmImpl::isPositionSafe(const Position3D& center) const {
    return classifyBlockerNear(center) == types::VoxelOccupancy::Empty;
}

// Segment-safety test - see header comment for why the BFS in
// findNearestReachableFrontierCell uses this as its edge test instead of
// requiring each node's own full neighborhood independently clear.
bool GreedyMappingAlgorithmImpl::isPathSafe(const Position3D& from, const Position3D& to) const {
    const double dx = (to.x - from.x).force_numerical_value_in(cm);
    const double dy = (to.y - from.y).force_numerical_value_in(cm);
    const double dz = (to.z - from.z).force_numerical_value_in(cm);
    const double distance_cm = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (distance_cm < 1e-9) {
        return isPositionSafe(to);
    }
    const auto scan = walkForward(from, dx / distance_cm, dy / distance_cm, dz / distance_cm, distance_cm);
    return scan.safe_distance_cm >= distance_cm - 1e-6;
}

// One forward walk answers both "how far can I safely go" and "why am I
// blocked" - never walked twice for the same decision. Resolution-cm sample
// spacing mirrors MappingAlgorithmImpl::isPathSafe's own granularity; safe
// given classifyBlockerNear's check_r margin already covers more than one
// sample spacing around every sample point.
GreedyMappingAlgorithmImpl::ForwardScanResult GreedyMappingAlgorithmImpl::walkForward(
        const Position3D& start, double dir_x, double dir_y, double dir_z, double max_distance_cm) const {
    ForwardScanResult result;
    if (max_distance_cm <= 0.0) {
        return result;
    }

    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const auto samples = static_cast<long>(std::ceil(max_distance_cm / res_cm));

    for (long i = 1; i <= samples; ++i) {
        const double distance_cm = (static_cast<double>(i) / static_cast<double>(samples)) * max_distance_cm;
        const Position3D sample{
            start.x + dir_x * distance_cm * x_extent[cm],
            start.y + dir_y * distance_cm * y_extent[cm],
            start.z + dir_z * distance_cm * z_extent[cm],
        };
        const auto blocker = classifyBlockerNear(sample);
        if (blocker != types::VoxelOccupancy::Empty) {
            result.blocker = blocker;
            return result;
        }
        result.safe_distance_cm = distance_cm;
    }
    return result;
}

std::array<long, 3> GreedyMappingAlgorithmImpl::cellIndex(const Position3D& pos) const {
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

Position3D GreedyMappingAlgorithmImpl::cellCenter(const std::array<long, 3>& index) const {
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

// Plain BFS, no scoring/tie-break/eligibility threshold - see header comment
// for why this is immune to the raster-order ambiguity that broke
// MappingAlgorithmImpl::findNextVantage: "does this cell border Unmapped" is
// a direct atVoxel() lookup on each of the 6 grid neighbors, never a
// sphere-neighborhood "nearest blocker" search.
std::optional<Position3D> GreedyMappingAlgorithmImpl::findNearestReachableFrontierCell(
        const Position3D& from, const std::set<std::array<long, 3>>& excluded) const {
    static constexpr std::array<std::array<long, 3>, 6> kOffsets{{
        {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1},
    }};

    const auto start_index = cellIndex(from);
    std::set<std::array<long, 3>> visited{start_index};
    std::deque<std::array<long, 3>> queue{start_index};

    while (!queue.empty()) {
        const auto current = queue.front();
        queue.pop_front();
        const Position3D current_center = cellCenter(current);

        for (const auto& offset : kOffsets) {
            const std::array<long, 3> neighbor{
                current[0] + offset[0], current[1] + offset[1], current[2] + offset[2]};
            if (visited.contains(neighbor)) {
                continue;
            }
            visited.insert(neighbor);

            const Position3D neighbor_center = cellCenter(neighbor);
            if (!output_map_.isInBounds(neighbor_center)) {
                continue;
            }
            if (!isPathSafe(current_center, neighbor_center)) {
                continue;
            }

            if (!excluded.contains(neighbor)) {
                for (const auto& sub_offset : kOffsets) {
                    const std::array<long, 3> sub_neighbor{
                        neighbor[0] + sub_offset[0], neighbor[1] + sub_offset[1], neighbor[2] + sub_offset[2]};
                    const Position3D sub_neighbor_center = cellCenter(sub_neighbor);
                    if (output_map_.isInBounds(sub_neighbor_center)
                        && output_map_.atVoxel(sub_neighbor_center) == types::VoxelOccupancy::Unmapped) {
                        return neighbor_center;
                    }
                }
            }

            queue.push_back(neighbor);
        }
    }
    return std::nullopt;
}

bool GreedyMappingAlgorithmImpl::anyUnmappedVoxelRemains() const {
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

Orientation GreedyMappingAlgorithmImpl::bearingTo(const Position3D& from, const Position3D& to) const {
    const double dx = (to.x - from.x).force_numerical_value_in(cm);
    const double dy = (to.y - from.y).force_numerical_value_in(cm);
    return Orientation{
        HorizontalAngle{si::atan2(dy * cm, dx * cm)},
        0.0 * altitude_angle[deg],
    };
}

types::MappingStepCommand GreedyMappingAlgorithmImpl::nextStep(const types::DroneState& state,
                                                               const types::LidarScanResult* latest_scan) {
    // DroneControlImpl always passes nullptr here (its own comment: "the
    // algorithm can read scan results from the output map") - all belief
    // comes from output_map_, which already reflects the most recent scan by
    // the time nextStep is called again.
    (void)latest_scan;

    const double res_cm = output_map_.getMapConfig().resolution.force_numerical_value_in(cm);
    const double max_advance_cm = drone_config_.max_advance.force_numerical_value_in(cm);
    const double max_elevate_cm = drone_config_.max_elevate.force_numerical_value_in(cm);
    const double max_rotate_deg = drone_config_.max_rotate.force_numerical_value_in(deg);

    // Bounded re-entry: needed whenever a target is reached, freshly
    // computed, or just proven unreachable and dropped in favor of a new
    // one - each of those is a single extra loop pass, so this stays small;
    // capped defensively so this can never hang even if that assumption is
    // ever violated.
    constexpr int kMaxInternalIterations = 8;
    for (int guard = 0; guard < kMaxInternalIterations; ++guard) {
        // ---- Arrived at pending_target_? ----
        if (pending_target_.has_value()) {
            const double dx = (pending_target_->x - state.position.x).force_numerical_value_in(cm);
            const double dy = (pending_target_->y - state.position.y).force_numerical_value_in(cm);
            const double dz = (pending_target_->z - state.position.z).force_numerical_value_in(cm);
            if (std::abs(dx) < res_cm && std::abs(dy) < res_cm && std::abs(dz) < res_cm) {
                pending_target_.reset();
            }
        }

        // ---- Always try to be heading toward *some* known frontier (see
        // class header for why this replaces "just keep going in whatever
        // heading you're already facing" - that default wandered in
        // place-bound loops through already-known territory). Recomputed
        // whenever unset, excluding any target(s) already proven
        // unreachable-by-simple-maneuvering from this exact position.
        //
        // No target may be findable yet - either genuinely nothing is left,
        // or (the bootstrap case: nothing has been scanned from anywhere
        // near here yet, so the safe graph itself is still empty) there's
        // simply nothing provably-safe to route through *yet*. Either way,
        // fall through to probing in the drone's current heading below
        // (has_target=false skips the alignment step and, on that probe
        // exhausting a full local revolution with nothing to show for it,
        // is what actually concludes the mission is done - seeing a target
        // isn't required to justify that, having failed to find *anything*
        // reachable at all after a full look-around is). ----
        if (!pending_target_.has_value()) {
            pending_target_ = findNearestReachableFrontierCell(state.position, excluded_targets_);
        }
        const bool has_target = pending_target_.has_value();
        if (std::getenv("GREEDY_DEBUG_TRACE") != nullptr) {
            fprintf(stderr, "[greedy] pos=(%.1f,%.1f,%.1f) heading=%.1f has_target=%d",
                   state.position.x.force_numerical_value_in(cm), state.position.y.force_numerical_value_in(cm),
                   state.position.z.force_numerical_value_in(cm),
                   state.heading.horizontal.force_numerical_value_in(deg), static_cast<int>(has_target));
            if (has_target) {
                fprintf(stderr, " target=(%.1f,%.1f,%.1f)", pending_target_->x.force_numerical_value_in(cm),
                       pending_target_->y.force_numerical_value_in(cm), pending_target_->z.force_numerical_value_in(cm));
            }
            fprintf(stderr, "\n");
        }

        // ---- Align heading toward pending_target_, if pursuing one ----
        if (has_target) {
            const Orientation desired_heading = bearingTo(state.position, *pending_target_);
            const double delta_deg = normalizeDeg(desired_heading.horizontal.force_numerical_value_in(deg)
                - state.heading.horizontal.force_numerical_value_in(deg));

            if (std::abs(delta_deg) > kEpsilonRotateDeg) {
                return rotateCommand(std::clamp(delta_deg, -max_rotate_deg, max_rotate_deg));
            }
        }

        // ---- Heading now matches pending_target_'s bearing (or there is no
        // target, so just probe in whatever heading we're already facing):
        // try to advance (or elevate, once a target's horizontal gap is
        // already closed and only a height difference remains) ----
        bool pursuing_vertical = false;
        double dir_x = si::cos(state.heading.horizontal).force_numerical_value_in(mp::one);
        double dir_y = si::sin(state.heading.horizontal).force_numerical_value_in(mp::one);
        double dir_z = 0.0;
        double max_step_cm = max_advance_cm;

        if (has_target) {
            const double dx = (pending_target_->x - state.position.x).force_numerical_value_in(cm);
            const double dy = (pending_target_->y - state.position.y).force_numerical_value_in(cm);
            const double dz = (pending_target_->z - state.position.z).force_numerical_value_in(cm);
            const double horizontal_dist_cm = std::sqrt(dx * dx + dy * dy);
            if (horizontal_dist_cm < res_cm && std::abs(dz) >= res_cm) {
                pursuing_vertical = true;
                dir_x = 0.0;
                dir_y = 0.0;
                dir_z = dz > 0.0 ? 1.0 : -1.0;
                max_step_cm = std::min(max_elevate_cm, std::abs(dz));
            } else {
                max_step_cm = std::min(max_advance_cm, horizontal_dist_cm);
            }
        }

        const auto scan = walkForward(state.position, dir_x, dir_y, dir_z, max_step_cm);
        if (scan.safe_distance_cm > (pursuing_vertical ? kEpsilonElevateCm : kEpsilonAdvanceCm)) {
            rotated_steps_since_stop_ = 0;
            excluded_targets_.clear(); // real movement - reassess reachability fresh from here.
            return pursuing_vertical ? elevateCommand(dir_z * scan.safe_distance_cm)
                                     : advanceCommand(scan.safe_distance_cm);
        }

        // ---- Blocked: find out why ----
        if (scan.blocker == types::VoxelOccupancy::Unmapped) {
            return scanAheadCommand();
        }

        // ---- Confirmed real obstacle/boundary in the way: scanning again
        // would teach nothing (requirement 4 - never do anything
        // unnecessary). Try working around it locally first. ----
        const double degrees_covered = static_cast<double>(rotated_steps_since_stop_) * max_rotate_deg;
        if (degrees_covered < 360.0 - kEpsilonRotateDeg) {
            ++rotated_steps_since_stop_;
            return rotateCommand(max_rotate_deg); // fixed-direction local detour/look-around search
        }

        // ---- A full local revolution turned up nothing usable. ----
        rotated_steps_since_stop_ = 0;
        if (has_target) {
            // This specific target is unreachable by simple maneuvering from
            // here - exclude it and pick a fresh one next iteration.
            excluded_targets_.insert(cellIndex(*pending_target_));
            pending_target_.reset();
            continue;
        }
        // No target existed and a full look-around confirmed nothing
        // advanceable/scannable in any direction either - genuinely done.
        return types::MappingStepCommand{
            std::nullopt,
            std::nullopt,
            anyUnmappedVoxelRemains() ? types::AlgorithmStatus::FinishedWithUnmappableVoxels
                                      : types::AlgorithmStatus::Finished,
        };
    }

    // Never actually expected to be reached - defensive only, so this can
    // never hang even if the guard above is somehow exhausted.
    return types::MappingStepCommand{
        std::nullopt,
        std::nullopt,
        anyUnmappedVoxelRemains() ? types::AlgorithmStatus::FinishedWithUnmappableVoxels
                                  : types::AlgorithmStatus::Finished,
    };
}

} // namespace drone_mapper
