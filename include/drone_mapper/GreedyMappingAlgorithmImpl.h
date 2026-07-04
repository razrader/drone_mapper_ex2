#pragma once

#include <drone_mapper/IMappingAlgorithm.h>

#include <array>
#include <optional>
#include <set>

namespace drone_mapper {

// Greedy, reactive, local mapping algorithm - a deliberately simpler
// alternative to MappingAlgorithmImpl's BFS vantage-selection design (see
// that class's own header for the coverage-gap bug that design carries).
//
// Core idea: always be heading toward the nearest reachable cell that still
// borders real unknown territory (found via a plain, unscored BFS - no
// eligibility threshold, no cost function, no tie-break); advance toward it
// using the largest chunk the belief map already proves safe; scan only
// when blocked by genuinely unknown territory (never re-scan an
// already-confirmed obstacle); locally rotate around a confirmed obstacle
// in the way; if a full local revolution can't get around it, the target is
// unreachable this way - drop it and pick a fresh nearest one. Has none of
// MappingAlgorithmImpl's eligibility-scoring/cost-function/waypoint-path
// machinery - there is no "pick the best distant vantage" step, so there is
// no candidacy heuristic left to get the wrong answer near boundaries.
//
// (Earlier version of this design defaulted to "just keep advancing in
// whatever heading you're already facing, only consult the frontier lookup
// once fully boxed in" - benchmarking showed this wanders in place-bound
// loops through already-known territory indefinitely in open rooms, since
// nothing ever redirected it. Making frontier-pursuit the default, not a
// last resort, fixes that without adding a tunable threshold: the
// alternative - "count how long you've been advancing through known space,
// then redirect" - would need an arbitrary constant to decide when to give
// up, which is exactly the kind of heuristic this design exists to avoid.)
//
// Standalone: not wired into SimulationRunFactoryImpl. For
// benchmarking/comparison against MappingAlgorithmImpl only, for now.
class GreedyMappingAlgorithmImpl final : public IMappingAlgorithm {
public:
    GreedyMappingAlgorithmImpl(const types::MissionConfigData& mission_config,
                              const types::LidarConfigData& lidar_config,
                              const types::DroneConfigData& drone_config,
                              const IMap3D& output_map);

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

private:
    // ---- Minimal persistent state (see class header for why this is
    // deliberately much smaller than MappingAlgorithmImpl's) ----

    // Counts consecutive in-place look-around/local-detour rotate commands
    // issued since the last successful advance/elevate - used only to
    // detect "tried every heading from here, still nothing usable" (a full
    // local revolution completed). Not incremented by the separate "align
    // heading toward pending_target_" rotates (see below) - those are
    // purposeful, not part of the search.
    int rotated_steps_since_stop_ = 0;

    // The drone tries to always have a purposeful destination: the nearest
    // reachable cell that still borders real unknown territory (see class
    // header). Recomputed via findNearestReachableFrontierCell whenever
    // unset - on arrival, or once a full local revolution proves the
    // current target unreachable by simple maneuvering. May legitimately
    // stay unset (findNearestReachableFrontierCell finding nothing) when
    // nothing has been scanned near here yet - the safe graph itself is
    // still empty at that point, not just lacking a frontier - in which
    // case nextStep falls back to probing in the drone's current heading
    // until a scan seeds the safe graph enough for a target to appear.
    // Covers both horizontal and vertical pursuit through one mechanism.
    std::optional<Position3D> pending_target_{};

    // Cell indices of targets just proven unreachable-by-simple-maneuvering
    // from the drone's *current* position - excluded from the next
    // findNearestReachableFrontierCell call so it doesn't just hand back the
    // same unreachable cell forever. Cleared on any real movement (advance
    // or elevate), since reachability can only be reassessed from a new
    // position.
    std::set<std::array<long, 3>> excluded_targets_{};

    // Result of walking forward from a point along a direction: how far the
    // belief map already proves clear, and - if that fell short of the
    // requested distance - the occupancy of whatever blocked further
    // progress. blocker is only meaningful when safe_distance_cm is less
    // than the distance requested from walkForward.
    struct ForwardScanResult {
        double safe_distance_cm = 0.0;
        types::VoxelOccupancy blocker = types::VoxelOccupancy::Empty;
    };

    // ---- Self-contained safety/geometry primitives (deliberately
    // duplicated, not shared with MappingAlgorithmImpl.cpp - see design
    // notes/PLAN.md for why). Mirrors MockMovement's real collision physics
    // (checkPointCollision's sphere-vs-AABB test, check_r = radius +
    // resolution/2) so belief and reality can never diverge. ----

    // Occupancy of the nearest non-Empty cell within check_r of `center`
    // (true sphere-vs-AABB test against output_map_), or Empty if nothing
    // blocks. The single safety authority everything else here relies on.
    // Unlike MappingAlgorithmImpl::nearestUnsafeCell, the caller never needs
    // this to identify one specific "nearest" cell for candidacy reasoning -
    // it is only ever used as a safe/unsafe-and-why classification, so a
    // raster-order "first hit" is unambiguous and correct for every use here.
    [[nodiscard]] types::VoxelOccupancy classifyBlockerNear(const Position3D& center) const;
    [[nodiscard]] bool isPositionSafe(const Position3D& center) const;

    // Whether the straight-line segment from `from` to `to` is fully clear
    // (every classifyBlockerNear sample along it is Empty) - the actual
    // criterion real movement depends on. Used as the safe-graph *edge* test
    // in findNearestReachableFrontierCell's BFS, deliberately instead of
    // requiring each candidate cell's own full surrounding neighborhood to
    // be independently clear (isPositionSafe): the directional (not
    // full-sphere) scanning this algorithm does only ever clears a thin
    // beam-width strip, not whole neighborhoods, so a whole-neighborhood
    // requirement would almost never be satisfied even one hop away from
    // already-traveled, provably-walkable space - silently defeating
    // frontier-seeking. A short segment-safety check matches what
    // walkForward/movement actually requires.
    [[nodiscard]] bool isPathSafe(const Position3D& from, const Position3D& to) const;

    // Walks forward from `start` along the unit direction (dir_x, dir_y,
    // dir_z) in resolution-sized increments (matching
    // MappingAlgorithmImpl::isPathSafe's own sampling granularity - a
    // resolution-cm spacing is sufficient given the check_r margin), up to
    // `max_distance_cm`. Stops at the first sample classifyBlockerNear finds
    // unsafe, recording that occupancy; used both to find the largest safe
    // advance/elevate chunk and to learn *why* progress is blocked, in a
    // single walk (never walked twice for the same decision).
    [[nodiscard]] ForwardScanResult walkForward(const Position3D& start, double dir_x, double dir_y,
                                                double dir_z, double max_distance_cm) const;

    // Offset-anchored grid helpers (output_map_'s own grid), matching
    // MappingAlgorithmImpl's cellIndex/cellCenter conventions.
    [[nodiscard]] std::array<long, 3> cellIndex(const Position3D& pos) const;
    [[nodiscard]] Position3D cellCenter(const std::array<long, 3>& index) const;

    // Plain BFS over the safe graph (isPositionSafe-true grid cells,
    // 6-connected, including +-z) starting from the drone's own cell.
    // Returns the first-found safe cell - other than one already in
    // `excluded` - that has at least one of its own 6 grid neighbors
    // classified exactly Unmapped by a direct atVoxel() lookup (never a
    // sphere-neighborhood search) - deliberately simpler than, and immune to
    // the raster-order ambiguity that broke, MappingAlgorithmImpl::
    // findNextVantage: there is no scoring, no tie-break, no eligibility
    // threshold, and no "nearest blocker in a neighborhood" reasoning at
    // all. std::nullopt if no such cell exists.
    [[nodiscard]] std::optional<Position3D> findNearestReachableFrontierCell(
        const Position3D& from, const std::set<std::array<long, 3>>& excluded) const;

    // Full mission-bounds sweep of output_map_ for any remaining Unmapped
    // voxel - only called once the fallback lookup finds nothing, to
    // classify Finished vs FinishedWithUnmappableVoxels.
    [[nodiscard]] bool anyUnmappedVoxelRemains() const;

    // Bearing (horizontal-only Orientation) from one position to another.
    [[nodiscard]] Orientation bearingTo(const Position3D& from, const Position3D& to) const;
};

} // namespace drone_mapper
