#pragma once

#include <drone_mapper/IMappingAlgorithm.h>

#include <array>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace drone_mapper {

// Design in one line: BFS to the nearest reachable grid cell that both
// borders real unknown territory *and* has enough of it nearby to be worth a
// stop, walk straight there one axis at a time, do one full fixed-direction
// sweep, repeat. See algorithm.md for the full design writeup and PLAN.md
// for how it got here.
//
// Frontier discovery (growFrontier/pending_unsafe_neighbors_/
// frontier_candidates_) is incremental, not a full BFS re-walk per call.
// Routing to an already-chosen cell is a plain BFS over the pre-verified
// known_safe_cells_ graph, no new safety checks needed.
//
// The drone is not guaranteed to sit exactly at a grid cell center (e.g.
// spawning on an exact resolution-multiple coordinate lands on a cell
// *boundary*), so a waypoint's live leg can have residual components on more
// than one axis even though the BFS route itself only ever moves one grid
// axis at a time. Movement closes the horizontal gap via a real bearing
// (bearingTo) rather than assuming a cardinal direction, and validates every
// chunk with isPathSafe before emitting it - the BFS only certifies
// grid-cell *centers*, not the continuous line an off-center drone travels.
//
// Wired into SimulationRunFactoryImpl as the production algorithm.
class MappingAlgorithmImpl final : public IMappingAlgorithm {
public:
    MappingAlgorithmImpl(const types::MissionConfigData& mission_config,
                                       const types::LidarConfigData& lidar_config,
                                       const types::DroneConfigData& drone_config,
                                       const IMap3D& output_map);

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

private:
    // A frontier candidate must have at least this many Unmapped cells
    // within lidar range to be worth stopping at - the one heuristic this
    // class has (see the class header for why it matters). Not rigorously
    // tuned.
    static constexpr int kMinUnmappedForVantage = 5;

    // Grid cell indices (see cellIndex) already fully swept - prevents
    // re-sweeping the same vantage and, once no eligible frontier remains
    // reachable, tells nextStep whether "nowhere to go" means "sweep here
    // first" (bootstrap/boxed-in) or "genuinely done".
    std::set<std::array<long, 3>> scanned_from_{};

    // Sweep directions (built once in the constructor): three altitude
    // bands, with a horizontal heading count sized so adjacent directions
    // leave no gap wider than one output voxel at the lidar's farthest
    // reach - z_min bounds FOV overlap near the drone, z_max bounds
    // resolution coverage at the farthest scanned point.
    [[nodiscard]] std::vector<Orientation> buildScanDirections() const;
    std::vector<Orientation> scan_directions_;
    std::vector<Orientation> scan_queue_{};

    // The current route to the chosen frontier cell: a sequence of maximal
    // straight-line waypoints (see findFrontierPath's run-merging), each an
    // exact grid cell center. Consecutive *waypoints* differ along a single
    // grid axis only (every underlying BFS step is axis-aligned) - but the
    // live leg from the drone's actual current position to whichever
    // waypoint is next may not be, since the drone isn't guaranteed to be
    // sitting exactly at a cell center itself (see class header). Empty when
    // no route is in progress.
    std::vector<Position3D> current_path_{};
    std::size_t path_index_ = 0;

    // Memoized "provably safe" grid cells, keyed by grid index - a pure
    // performance cache (the "Minkowski sum" idea: inflate once, reuse many
    // times), not a design change: Empty is permanent ground truth (a scan
    // never turns Empty back into Unmapped/Occupied), so a grid cell found
    // safe here can never become unsafe later. Without this,
    // findFrontierPath's BFS re-derives the full O(check_r^3) neighborhood
    // scan for every already-explored interior cell on every single call.
    // Populated only from isPositionSafe's own grid-aligned queries
    // (cellCenter(index) lookups from findFrontierPath); isPathSafe's
    // continuous, generally off-grid samples are never cached, since caching
    // by grid index would be unsound for a query point that isn't a cell
    // center.
    mutable std::set<std::array<long, 3>> known_safe_cells_{};

    // Grid cells the drone's own physical body has been proven to genuinely
    // overlap while resting there without a collision (see
    // markCurrentPositionBodySafe) - the SELF-ADJACENT HAZARD fix. Permanent
    // and only ever grows, same guarantee as known_safe_cells_ above.
    mutable std::set<std::array<long, 3>> known_body_safe_cells_{};

    // ---- Incremental frontier tracking, built on top of known_safe_cells_
    // (see growFrontier). Motivation: even with known_safe_cells_ making
    // each individual safety check O(1), the original findFrontierPath
    // still re-walked the *entire* already-explored safe region from the
    // drone's current position on every single call that needed a new
    // target - cheap per cell, but the walk itself still touched every
    // explored cell again and again as the mapped region grew. These three
    // members turn that into genuinely incremental, amortized-once-per-cell
    // work instead. ----

    // Known-safe cells whose own 6 face-neighbors haven't been examined
    // yet. Each cell is pushed here exactly once (when first confirmed
    // safe) and popped exactly once (when its neighbors are examined) -
    // never revisited after that, unlike pending_unsafe_neighbors_ below.
    std::vector<std::array<long, 3>> unexpanded_safe_cells_{};

    // Cells adjacent to some known-safe cell that are not themselves known
    // safe yet - re-examined on every growFrontier() call, since a cell
    // blocked only by Unmapped territory may become safe later once that
    // territory is scanned from elsewhere. This set is always small (the
    // boundary of the explored region), never the whole interior, which is
    // what keeps growFrontier() cheap as the mission progresses.
    std::set<std::array<long, 3>> pending_unsafe_neighbors_{};

    // Currently-believed-eligible target cells (safe, not yet
    // scanned_from_, bordersUnmappedFrontier, hasEnoughUnmappedNearby) -
    // discovered incrementally by growFrontier, re-validated lazily by
    // pickNearestCandidate at selection time rather than proactively
    // pruned, since eligibility here is monotonic: Unmapped territory only
    // ever shrinks, so a candidate that stops qualifying can never qualify
    // again later.
    std::set<std::array<long, 3>> frontier_candidates_{};

    // ---- Safety (single authority, deliberately kept identical to
    // MockMovement's own real-collision math - see MockMovement.cpp's
    // checkPointCollision - so belief and reality can never diverge).
    // classifyBlockerNear
    // returns Empty when clear, or the occupancy of whatever's blocking -
    // isPositionSafe is just classifyBlockerNear(...) == Empty. The
    // non-Empty result matters on its own: because isPositionSafe's check_r
    // margin (radius + resolution/2) always exceeds half a resolution, a
    // cell that passes isPositionSafe can never itself have a non-Empty
    // face-neighbor - the safe region always ends strictly inside the known-
    // Empty region. So "does this safe cell border Unmapped" is never true
    // by direct adjacency; what bordersUnmappedFrontier (below) actually
    // asks is "is one of my face-neighbors - itself unsafe, one step outside
    // the safe region - unsafe specifically because of Unmapped territory,
    // as opposed to a real obstacle".
    //
    // SELF-ADJACENT HAZARD: a lidar beam reporting "too close to measure" (closer
    // than the lidar's own z_min) marks its near segment PotentiallyOccupied,
    // which can land within the drone's own safety margin at its own current
    // position - without exempting it, that self-inflicted ambiguity would
    // permanently unsafe the drone's own resting spot and it could never
    // move at all (found via a real reproduction: house_mission_lower,
    // drone spawns 10cm above the floor with a 20cm lidar z_min). Fixed via
    // known_body_safe_cells_/markCurrentPositionBodySafe: cells the drone's
    // own physical body genuinely, provably overlaps right now are
    // permanently exempt (checked below, right alongside the Empty check),
    // rather than a wider proximity-based heuristic - an earlier attempt
    // exempted a wider, check_r-sized zone around the drone's current
    // position as an optimistic heuristic; that let this class treat an
    // unconfirmed cell as safe for movement validation, and a real
    // MockMovement collision resulted in testing (drone_large + lidar_short).
    [[nodiscard]] types::VoxelOccupancy classifyBlockerNear(const Position3D& center) const;

    // SELF-ADJACENT HAZARD fix: marks every cell the drone's own physical
    // body (true radius, no padding) genuinely intersects at `center` as
    // permanently, provably safe in known_body_safe_cells_ - see that
    // member's comment and classifyBlockerNear's header comment above.
    void markCurrentPositionBodySafe(const Position3D& center) const;

    // Only ever called with an exact grid cell center (cellCenter(index)) -
    // that discipline is what makes known_safe_cells_ correct to key by
    // cellIndex(center). Continuous, generally off-grid queries must use
    // isPathSafe below instead, never this.
    [[nodiscard]] bool isPositionSafe(const Position3D& center) const;

    // Segment-safety test for the live leg from `from` (the drone's actual,
    // possibly off-grid-center position) to `to` - samples classifyBlockerNear
    // every resolution-cm step along the straight line; safe because each
    // point-check's check_r margin already covers more than one sample
    // spacing around every sample point, so there is no gap a thin wall
    // could hide in between samples.
    [[nodiscard]] bool isPathSafe(const Position3D& from, const Position3D& to) const;

    // Horizontal-only bearing from `from` to `to` - used to close the
    // horizontal gap toward a waypoint via the drone's actual heading,
    // instead of assuming the remaining delta is already a cardinal
    // (0/90/180/270) direction (see class header for why that assumption
    // doesn't always hold).
    [[nodiscard]] Orientation bearingTo(const Position3D& from, const Position3D& to) const;

    // ---- Grid helpers (output_map_'s own grid) ----
    [[nodiscard]] std::array<long, 3> cellIndex(const Position3D& pos) const;
    [[nodiscard]] Position3D cellCenter(const std::array<long, 3>& index) const;

    // Collapses a start-to-target grid-cell route (cells[0] == start) into
    // maximal straight-line waypoints - shared by routeTo.
    [[nodiscard]] std::vector<Position3D> mergeIntoWaypoints(const std::vector<std::array<long, 3>>& cells) const;

    // Whether any of `index`'s 6 face-neighbors is unsafe specifically
    // because of Unmapped territory - see classifyBlockerNear's comment for
    // why this must ask "why is my neighbor unsafe" rather than checking
    // `index`'s own face-neighbors' raw occupancy directly.
    [[nodiscard]] bool bordersUnmappedFrontier(const std::array<long, 3>& index) const;

    // Counts Unmapped cells within lidar range of `from`, stopping as soon
    // as the count reaches kMinUnmappedForVantage (callers only ever compare
    // against that one threshold). A plain bounded-box scan, not occlusion-
    // aware or shell-expanding - a deliberate simplicity tradeoff, acceptable
    // because this is only ever called on cells already known (via
    // bordersUnmappedFrontier) to have at least one Unmapped neighbor, so it
    // hits the threshold quickly in practice.
    [[nodiscard]] bool hasEnoughUnmappedNearby(const Position3D& from) const;

    // Whether every mission-bounds voxel has been resolved past Unmapped -
    // distinguishes Finished from FinishedWithUnmappableVoxels.
    [[nodiscard]] bool anyUnmappedVoxelRemains() const;

    // Expands the incrementally-tracked safe frontier (unexpanded_safe_cells_
    // / pending_unsafe_neighbors_ / frontier_candidates_ - see their
    // comments) from `from`, looping until either at least one eligible
    // candidate exists in frontier_candidates_ or a fixed point is reached
    // (nothing left to promote right now) - the same "found or fully
    // exhausted" completeness guarantee the old single-pass BFS had, just
    // spread incrementally across calls instead of redone from scratch
    // every time.
    void growFrontier(const Position3D& from);

    // Picks the candidate in frontier_candidates_ nearest to `from` by
    // straight-line distance (a cheap heuristic - the actual route distance
    // is computed separately by routeTo once a target is chosen). Lazily
    // re-validates each candidate first (still not scanned_from_, still
    // bordersUnmappedFrontier, still hasEnoughUnmappedNearby) and drops any
    // that no longer qualify - sound because eligibility here only ever
    // becomes false, never becomes true again later (see
    // frontier_candidates_'s comment). Returns nullopt if nothing currently
    // qualifies.
    [[nodiscard]] std::optional<std::array<long, 3>> pickNearestCandidate(const Position3D& from);

    // BFS from `from` to `target`, purely over the already-known
    // known_safe_cells_ graph (no new isPositionSafe calls needed - every
    // cell involved was already proven safe by growFrontier) - cheap graph
    // traversal to a specific, already-chosen goal, not a search for one.
    // Returns the route as maximal straight-line waypoints (same run-length
    // merging as before), or nullopt if `target` is unreachable from `from`
    // (not expected to ever happen: known_safe_cells_ is one connected
    // component by construction, grown outward from the drone's own start).
    [[nodiscard]] std::optional<std::vector<Position3D>> routeTo(const Position3D& from,
                                                                  const std::array<long, 3>& target) const;

    // Last-resort fallback for once growFrontier has fully exhausted the
    // *eligible* (hasEnoughUnmappedNearby) frontier: scans the now-fully-
    // discovered known_safe_cells_ for any cell - no matter how little
    // Unmapped territory it borders - that isn't scanned_from_ and does
    // bordersUnmappedFrontier. Without this, a genuinely reachable but
    // small pocket of leftover Unmapped voxels (common near the mission's
    // own height boundary, where the safety margin fragments what's left
    // into scraps too small to ever clear kMinUnmappedForVantage) would
    // never be visited at all, and the mission would conclude
    // FinishedWithUnmappableVoxels while still-reachable territory sat
    // unclaimed - not because it was unreachable, but because it never
    // looked worth a special trip by a threshold meant for a different
    // purpose (keeping *active* exploration efficient, not writing off a
    // final cleanup). Cheap to run precisely because known_safe_cells_ is
    // already fully expanded by the time this is called - no new discovery
    // or safety checks needed, just a linear scan of an already-known set.
    // Picks the nearest such cell by straight-line distance, same heuristic
    // as pickNearestCandidate. Returns nullopt if truly nothing qualifies.
    [[nodiscard]] std::optional<std::array<long, 3>> findMoppedUpCandidate(const Position3D& from) const;

    // Ensures the frontier is grown enough to have a candidate (growFrontier),
    // picks the nearest one (pickNearestCandidate), and routes to it
    // (routeTo). If growFrontier fully exhausts the eligible frontier with
    // nothing found, falls back to findMoppedUpCandidate before finally
    // giving up. Returns nullopt only once neither finds anything.
    [[nodiscard]] std::optional<std::vector<Position3D>> findFrontierPath(const Position3D& from);

    // Fills scan_queue_ with scan_directions_ for a fresh sweep at the
    // drone's current position, and returns its first command - shared by
    // every "sweep here" call site (arrival at a chosen vantage, bootstrap/
    // boxed-in, and the defensive fallback below).
    types::MappingStepCommand beginSweepAndPopFirst();

    // Debug aid, not part of the design: writes the current output_map_
    // state as a numbered .npy snapshot plus an index.jsonl entry - a no-op
    // unless MAPPING_DEBUG_SNAPSHOTS names a directory.
    mutable std::size_t snapshot_counter_ = 0;
    void dumpDebugSnapshot(std::size_t step_index, const Position3D& drone_pos) const;
};

} // namespace drone_mapper
