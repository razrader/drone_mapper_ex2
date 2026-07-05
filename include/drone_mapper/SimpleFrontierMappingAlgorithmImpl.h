#pragma once

#include <drone_mapper/IMappingAlgorithm.h>

#include <array>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace drone_mapper {

// A third mapping algorithm, deliberately aimed at "simple to write, simple
// to understand, good enough results" rather than either extreme already in
// the codebase: MappingAlgorithmImpl (best coverage, but ~1000 lines with a
// cost-function tie-break, waypoint collapsing over continuous-space paths,
// and a 4096-iteration internal state machine) or GreedyMappingAlgorithmImpl
// (much simpler, but a single unscored "nearest frontier cell" BFS with no
// eligibility bar - see that class's own benchmark results - stops at
// low-value vantages constantly and never once completed a mission in
// testing on the project's real scenarios, only ever hitting max_steps).
//
// Core idea, in one line: BFS to the nearest reachable grid cell that both
// borders real unknown territory *and* has enough of it nearby to be worth a
// stop, walk straight there one axis at a time, do one full fixed-direction
// sweep, repeat. The single change from GreedyMappingAlgorithmImpl's design
// that matters most is that eligibility bar (kMinUnmappedForVantage below) -
// see benchmark numbers in PLAN.md/algorithm.md for why.
//
// Deliberately simpler than both existing algorithms in two concrete ways:
// 1. No cost function / tie-break: the BFS returns the first eligible
//    candidate it finds, which is already nearest-by-hop-count. No zigzag
//    penalty, no heading-based scoring.
// 2. No waypoint collapsing beyond simple run-length merging of consecutive
//    same-direction BFS grid steps (see findFrontierPath) - no maximal-
//    waypoint geometry beyond that.
//
// An earlier draft of this class also claimed "no continuous-space path
// planning - every waypoint is a pure single-axis move" and "no
// re-validation of a chosen path." Both turned out to be unsound and were
// walked back after a real collision surfaced in benchmarking (drone_large +
// house_mission_lower): the drone's actual position is not guaranteed to sit
// exactly at a grid cell center (e.g. right after spawning on an exact
// resolution-multiple coordinate, which lands on a cell *boundary*, not a
// center), so a waypoint's true remaining delta can have small residual
// components on more than one axis even though the BFS route itself only
// ever moves one grid axis at a time. This class now closes the horizontal
// gap via a real bearing (bearingTo, same idea as
// GreedyMappingAlgorithmImpl's) before advancing, exactly like `planLeg` and
// Greedy already do, and validates each movement chunk with isPathSafe
// before emitting it rather than trusting the BFS-derived waypoint blindly -
// the BFS only certifies grid-cell *centers*, not the continuous line a
// slightly-off-center drone actually has to travel to reach one.
//
// Target *discovery* (which cell to head toward next) is also no longer a
// single BFS re-run from scratch each call: see growFrontier/
// pending_unsafe_neighbors_/frontier_candidates_ below for the incremental
// version, added once the safe-cell cache made individual safety checks
// cheap enough that the remaining cost - re-walking the entire already-
// explored interior on every call just to reach the frontier boundary again
// - became the dominant one. Target *routing* (getting to an already-chosen
// cell) is still a BFS, just over the pre-verified known_safe_cells_ graph
// directly, with no new safety checks needed.
//
// Standalone: not wired into SimulationRunFactoryImpl. For
// benchmarking/comparison against the other two algorithms only, for now.
class SimpleFrontierMappingAlgorithmImpl final : public IMappingAlgorithm {
public:
    SimpleFrontierMappingAlgorithmImpl(const types::MissionConfigData& mission_config,
                                       const types::LidarConfigData& lidar_config,
                                       const types::DroneConfigData& drone_config,
                                       const IMap3D& output_map);

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

private:
    // A frontier candidate must have at least this many Unmapped cells
    // within lidar range to be worth stopping at - the one heuristic this
    // class has, and the single biggest reason it beats
    // GreedyMappingAlgorithmImpl (which has no such bar at all: see the
    // benchmark numbers this class was designed in response to). Not
    // rigorously tuned, same honest caveat as MappingAlgorithmImpl's own
    // kMinUnmappedForVantage.
    static constexpr int kMinUnmappedForVantage = 5;

    // Grid cell indices (see cellIndex) already fully swept - prevents
    // re-sweeping the same vantage and, once no eligible frontier remains
    // reachable, tells nextStep whether "nowhere to go" means "sweep here
    // first" (bootstrap/boxed-in) or "genuinely done".
    std::set<std::array<long, 3>> scanned_from_{};

    // Sweep directions (built once in the constructor): three altitude
    // bands, with a horizontal heading count sized so adjacent directions
    // leave no gap wider than one output voxel at the lidar's farthest
    // reach - same z_min (FOV overlap)/z_max (resolution coverage) reasoning
    // as MappingAlgorithmImpl::buildScanDirections, mirrored here rather
    // than shared (see the safety-check duplication comment above).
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

    // Position an issued advance/elevate command was expected to move the
    // drone away from - set right before returning such a command, checked
    // at the top of the next nextStep() call. See DroneControlImpl's own
    // comment: a rejected movement (belief and real physics can
    // structurally disagree) is recoverable, not mission-fatal, but since
    // this class recomputes its next command fresh from the live position
    // every call (no queued multi-step plan the way MappingAlgorithmImpl
    // has), a naive retry would just recompute and reissue the identical
    // failing command forever - this is what lets nextStep detect the
    // failure and abandon the route instead.
    std::optional<Position3D> last_movement_from_{};

    // Memoized "provably safe" grid cells, keyed by grid index - a pure
    // performance cache (the "Minkowski sum" idea: inflate once, reuse many
    // times), not a design change, and the same reasoning
    // MappingAlgorithmImpl's own known_safe_cells_ relies on: Empty is
    // permanent ground truth (a scan never turns Empty back into
    // Unmapped/Occupied), so a grid cell found safe here can never become
    // unsafe later. Without this, findFrontierPath's BFS re-derives the full
    // O(check_r^3) neighborhood scan for every already-explored interior
    // cell on every single call - the same redundant-recomputation bug
    // MappingAlgorithmImpl had before that cache was added. Populated only
    // from isPositionSafe's own grid-aligned queries (cellCenter(index)
    // lookups from findFrontierPath); isPathSafe's continuous, generally
    // off-grid samples are never cached, for the same reason
    // MappingAlgorithmImpl's cache excludes those.
    mutable std::set<std::array<long, 3>> known_safe_cells_{};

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

    // ---- Safety (single authority, mirrors MockMovement's real physics -
    // see GreedyMappingAlgorithmImpl.cpp's identical version for why this is
    // deliberately duplicated rather than shared). classifyBlockerNear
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
    // SELF-ADJACENT HAZARD (see MappingAlgorithmImpl::isPositionSafe's
    // identical note): a lidar beam reporting "too close to measure" (closer
    // than the lidar's own z_min) marks its near segment PotentiallyOccupied,
    // which can land within the drone's own safety margin at its own current
    // position - without `exempt`, that self-inflicted ambiguity would
    // permanently unsafe the drone's own resting spot and it could never
    // move at all (found via a real reproduction: house_mission_lower,
    // drone spawns 10cm above the floor with a 20cm lidar z_min). `exempt`
    // maps a PotentiallyOccupied cell already within check_r of the drone's
    // actual current live position (see nearbyNonEmptyCells) to how far it
    // was at that moment - excluding exactly that self-inflicted hazard
    // without weakening safety anywhere else: a genuinely new hazard
    // elsewhere is never in `exempt` and still fully blocks, and a forgiven
    // cell only stays forgiven for samples that don't creep *closer* to it
    // than the drone already was (a plain "forgiven or not" set let the
    // drone gradually approach a real hazard one step at a time - found via
    // a real reproduction: drone_large + lidar_short, ended in an actual
    // MockMovement collision). Defaults to empty (no exemption) for callers
    // not evaluating movement from a live position.
    [[nodiscard]] types::VoxelOccupancy classifyBlockerNear(
        const Position3D& center, const std::map<std::array<long, 3>, double>& exempt = {}) const;

    // Collects every PotentiallyOccupied cell within check_r of `center`
    // (unlike classifyBlockerNear, which stops at the first non-Empty cell
    // of any kind) - builds the per-call `exempt` map from a live position,
    // keyed by cell index with the squared distance from `center` at capture
    // time. Never cached, never permanent: recomputed fresh from wherever
    // the drone actually is right now. See classifyBlockerNear's header
    // comment for why this exists and why only PotentiallyOccupied is ever
    // eligible.
    [[nodiscard]] std::map<std::array<long, 3>, double> nearbyNonEmptyCells(const Position3D& center) const;

    // Only ever called with an exact grid cell center (cellCenter(index)) -
    // that discipline is what makes known_safe_cells_ correct to key by
    // cellIndex(center). Continuous, generally off-grid queries must use
    // isPathSafe below instead, never this. `exempt` is only ever consulted
    // as a fallback when the cell isn't genuinely safe, and that fallback
    // result is deliberately never cached into known_safe_cells_ - see
    // classifyBlockerNear's header comment for why.
    [[nodiscard]] bool isPositionSafe(const Position3D& center,
                                      const std::map<std::array<long, 3>, double>& exempt = {}) const;

    // Segment-safety test for the live leg from `from` (the drone's actual,
    // possibly off-grid-center position) to `to` - samples classifyBlockerNear
    // every resolution-cm step along the straight line, same spacing
    // GreedyMappingAlgorithmImpl/MappingAlgorithmImpl already use, safe for
    // the same reason: each point-check's check_r margin already covers more
    // than one sample spacing around every sample point, so there is no gap
    // a thin wall could hide in between samples.
    [[nodiscard]] bool isPathSafe(const Position3D& from, const Position3D& to,
                                  const std::map<std::array<long, 3>, double>& exempt = {}) const;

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
    // aware and not shell-expanding like MappingAlgorithmImpl's equivalent -
    // a deliberate simplicity tradeoff, acceptable because this is only ever
    // called on cells already known (via bordersUnmappedFrontier) to have at
    // least one Unmapped neighbor, so it hits the threshold quickly in
    // practice.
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

    // TEMP (debugging aid, not part of the design): writes the current
    // output_map_ state as a numbered .npy snapshot plus an index.jsonl
    // entry - a no-op unless MAPPING_DEBUG_SNAPSHOTS names a directory. Lets
    // scripts/snapshots_to_viewer.py render a step-by-step GUI of a run.
    mutable std::size_t snapshot_counter_ = 0;
    void dumpDebugSnapshot(std::size_t step_index, const Position3D& drone_pos) const;
};

} // namespace drone_mapper
