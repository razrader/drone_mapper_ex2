#pragma once

#include <drone_mapper/IMappingAlgorithm.h>

#include <array>
#include <cstddef>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace drone_mapper {

// Safe-graph vantage exploration algorithm - see PLAN.md for the full
// design rationale. Core idea: plan movement only through cells the
// belief map proves are drone-safe (isPositionSafe), pick the
// nearest-and-most-ahead safe cell that still borders enough unmapped
// territory to be worth a stop, sweep it, repeat. This guarantees every
// proposed route is already sphere-feasible (no choose-then-reject churn)
// and that scanning happens only at deliberately chosen vantages, never at
// incidental route corners.
class MappingAlgorithmImpl final : public IMappingAlgorithm {
public:
    MappingAlgorithmImpl(const types::MissionConfigData& mission_config,
                         const types::LidarConfigData& lidar_config,
                         const types::DroneConfigData& drone_config,
                         const IMap3D& output_map);

    [[nodiscard]] types::MappingStepCommand nextStep(const types::DroneState& state,
                                                     const types::LidarScanResult* latest_scan) override;

private:
    // ---- Scan-in-place state ----
    std::vector<Orientation> scan_queue_{};
    std::size_t scan_index_ = 0;
    std::deque<types::MappingStepCommand> pending_commands_{};

    // Fixed full-sphere scan sweep directions (relative to heading), sized
    // to the lidar's field of view - see buildScanDirections(). Computed
    // once. Fired exactly once per vantage (see nextStep) - never at
    // incidental route waypoints.
    std::vector<Orientation> scan_directions_;

    // Grid cell indices (see cellIndex) the drone has already fully swept
    // from - guarantees every safe cell is used as a vantage at most once,
    // which is what makes the mission provably finite.
    std::set<std::array<long, 3>> scanned_from_{};

    // Memoized "provably safe" grid cells (see findNextVantage), keyed by
    // grid index - a pure performance cache, not a design change. Safe to
    // cache forever and only ever grow: nearestUnsafeCell(cellCenter(index))
    // returns nullopt exactly when every cell in the check_r neighborhood is
    // already classified Empty, and Empty is permanent ground truth (a scan
    // never turns an Empty voxel back into Unmapped/Occupied) - so once a
    // grid cell is found safe here it can never become unsafe later.
    // Without this, findNextVantage's BFS re-derives the full O(check_r^3)
    // sphere-vs-AABB neighborhood scan for every already-known-safe interior
    // cell on every single call, which is what made per-step cost grow
    // roughly with the size of the already-explored region (near-quadratic
    // over a full mission) - see CLAUDE.md's performance finding. Populated
    // only from findNextVantage's own grid-aligned neighbor lookups
    // (cellCenter(index) queries); intentionally not threaded through
    // nearestUnsafeCell's general (arbitrary continuous position) contract,
    // since fractional, non-cell-centered queries (e.g. isPathSafe's
    // sub-resolution samples) don't map cleanly onto a single grid index.
    mutable std::set<std::array<long, 3>> known_safe_cells_{};

    // A single stop along the current route to the chosen vantage - a
    // maximal straight-line waypoint on the safe graph (see
    // collapseToMaximalWaypoints). Always an exact cell center.
    struct Waypoint {
        Position3D position{};
    };

    // ---- Vantage pursuit ----
    // The current route to the chosen vantage, as maximal straight-line
    // waypoints - see findNextVantage. Reset to nullopt once fully walked;
    // arrival triggers a sweep directly (see nextStep), never a further
    // path lookup for the same stop.
    std::optional<std::vector<Waypoint>> current_path_{};
    std::size_t path_index_ = 0; // index into current_path_ of the next waypoint to reach

    // Position an issued advance/elevate command was expected to move the
    // drone away from - set right before returning such a command, checked
    // at the top of the next nextStep() call. See DroneControlImpl's own
    // comment: a rejected movement (belief and real physics can
    // structurally disagree) is recoverable, not mission-fatal, but the
    // rest of an in-progress leg's queued commands become stale once one of
    // them didn't actually happen - this is what lets nextStep detect that
    // and replan instead of blindly continuing.
    std::optional<Position3D> last_movement_from_{};

    // ---- Vantage-selection heuristics (see findNextVantage) ----
    // Minimum Unmapped cells (within lidar range) a border cell must see to
    // be worth stopping at - the sole knob controlling vantage density and
    // hence how many sweeps the mission needs. Heuristic, not derived -
    // revisit if benchmarking shows it's poorly chosen. See PLAN.md.
    static constexpr long kMinUnmappedForVantage = 5;
    // Weight (cm of path cost per degree of required turn) added when
    // ranking candidate vantages - damps zigzagging between similarly-close
    // candidates by preferring ones roughly ahead of the current heading
    // over ones behind/beside it. Heuristic, not derived - revisit if
    // benchmarking shows it's poorly chosen. See PLAN.md.
    static constexpr double kZigzagTurnPenaltyCmPerDeg = 3.0;

    [[nodiscard]] std::vector<Orientation> buildScanDirections() const;

    // Single, strict safety authority: true continuous sphere-vs-AABB
    // geometry (check_r = radius + half a voxel margin) against output_map_,
    // deliberately kept identical to MockMovement::checkPointCollision's real
    // collision math (see src/MockMovement.cpp) so the algorithm's belief
    // about safety can never diverge from what the simulator actually
    // enforces. Unsafe if the drone's collision sphere overlaps any nearby
    // cell not classified Empty (Occupied, PotentiallyOccupied, Unmapped, and
    // OutOfBounds all count as unsafe here) - broader than MockMovement,
    // which only ever sees Occupied/Empty/OutOfBounds on the ground-truth
    // hidden map; treating PotentiallyOccupied/Unmapped as blocking too is
    // this algorithm's own intentionally cautious policy toward uncertain
    // belief-map cells, layered on top of the shared geometry, not a
    // divergence from it. Both real safety decisions and debug narration of a
    // rejection go through nearestUnsafeCell (below) - never a duplicated
    // implementation. This predicate now does double duty as the "safe
    // graph" test used by findNextVantage - a cell is passable iff a drone
    // centered there is provably clear. See PLAN.md for the full design
    // writeup, including the fixture-clearance findings that motivated
    // continuous (not grid-inflated) geometry.
    //
    // SELF-ADJACENT HAZARD: a lidar beam that hits an obstacle closer than
    // the lidar's own z_min reports a zero-distance ("too close to measure")
    // reading, which marks that beam's near segment PotentiallyOccupied -
    // including, often, cells within the drone's own current safety margin
    // (e.g. a straight-down beam when the drone is flying lower than z_min
    // above the floor). Without `exempt`, that self-inflicted ambiguity
    // permanently unsafes the drone's own resting spot, so isPathSafe's
    // very first sample can never pass and the drone can never move at all
    // (found via a real reproduction: house_mission_lower, drone spawns
    // 10cm above the floor with a 20cm lidar z_min). `exempt` maps a
    // PotentiallyOccupied cell already within check_r of the drone's actual
    // current live position (see nearbyNonEmptyCells) to how far it was at
    // that moment - excluding exactly that self-inflicted hazard from
    // counting as unsafe, without weakening safety anywhere else: a
    // genuinely new hazard elsewhere is never in `exempt` and still fully
    // blocks, and a forgiven cell only stays forgiven for samples that don't
    // creep *closer* to it than the drone already was (a plain "forgiven or
    // not" set let the drone gradually approach a real hazard one step at a
    // time, each step individually "close to wherever it currently was" -
    // found via a real reproduction: SimpleFrontierMappingAlgorithmImpl,
    // drone_large + lidar_short, ended in an actual MockMovement collision).
    // Defaults to empty (no exemption) for callers not evaluating movement
    // from a live position.
    [[nodiscard]] bool isPositionSafe(const Position3D& center,
                                      const std::map<std::array<long, 3>, double>& exempt = {}) const;

    // True geometric sphere-vs-box proximity check against nearby cells not
    // classified Empty and not forgiven by `exempt` (see isPositionSafe's
    // header comment) - the sole test behind isPositionSafe. Searches a
    // bounded neighborhood (radius/resolution cells out, +1 for safety)
    // using each candidate cell's own true bounds, clamping the drone's
    // position into that box - the standard sphere-vs-AABB overlap test,
    // same math the debug GUI's footprint rendering uses
    // (scripts/snapshots_to_viewer.py) and MockMovement's own
    // checkPointCollision (src/MockMovement.cpp). Returns the offending
    // cell's center if the drone's collision sphere (check_r = radius + half
    // a voxel) would overlap it, else std::nullopt.
    [[nodiscard]] std::optional<Position3D> nearestUnsafeCell(
        const Position3D& center, const std::map<std::array<long, 3>, double>& exempt = {}) const;

    // Collects every PotentiallyOccupied cell within check_r of `center`
    // (unlike nearestUnsafeCell, which stops at the first non-Empty cell of
    // any kind) - builds the per-call `exempt` map from a live position,
    // keyed by cell index with the squared distance from `center` at capture
    // time (see isPositionSafe's header comment for why that distance
    // matters). Never cached, never permanent: recomputed fresh from
    // wherever the drone actually is right now, so it only ever forgives
    // what's near the drone's real current spot, not a lasting property of
    // any cell. Only PotentiallyOccupied is ever eligible - Occupied is
    // confirmed ground truth and must never be forgiven, Unmapped is
    // genuinely unexplored, not a resolved ambiguity.
    [[nodiscard]] std::map<std::array<long, 3>, double> nearbyNonEmptyCells(const Position3D& center) const;

    // Mirrors MockMovement::checkCollision: samples isPositionSafe along the
    // straight line from start to end at resolution spacing.
    [[nodiscard]] bool isPathSafe(const Position3D& start, const Position3D& end,
                                  const std::map<std::array<long, 3>, double>& exempt = {}) const;

    // Answers a narrower question than nearestUnsafeCell: does *any* Unmapped
    // cell exist within the same check_r-sized neighborhood around `center`,
    // regardless of whether it's the (raster-order) "nearest" hit. Exists
    // solely to patch one specific candidacy blind spot in findNextVantage -
    // see its call site and PLAN.md's Addendum 24 for why: near the
    // mission's own height/edge boundary, nearestUnsafeCell's fixed raster
    // scan order can report an OutOfBounds cell (the map edge) as the
    // blocker even when genuinely Unmapped territory also sits in range,
    // masking it from the old Unmapped-blocker-only candidacy test. Not a
    // general replacement for that test (deliberately consulted only when
    // the reported blocker is OutOfBounds) - a global swap was tried
    // earlier and regressed badly (see PLAN.md Addendum 23). Does not
    // duplicate nearestUnsafeCell's role as the safety authority - never
    // used for movement/collision decisions, read-only exploration
    // bookkeeping only.
    [[nodiscard]] bool hasUnmappedNearby(const Position3D& center) const;

    // Replays MockMovement::advance()/elevate()'s exact destination formula
    // (see MockMovement.cpp) so predicted positions are bit-identical to
    // what MockMovement will actually compute for the same command from the
    // same live state - must stay in sync with that file if it ever changes.
    [[nodiscard]] Position3D predictAdvance(const Position3D& pos, const Orientation& heading,
                                            PhysicalLength distance) const;
    [[nodiscard]] Position3D predictElevate(const Position3D& pos, PhysicalLength distance) const;

    // Result of attempting to travel from a start position toward a target:
    // however far validation allowed (possibly the whole distance, possibly
    // nothing). made_progress is false only when the very first sub-step
    // failed - in that case commands is empty and end_position == the start
    // passed in.
    struct LegPlan {
        std::deque<types::MappingStepCommand> commands{};
        Position3D end_position{};
        Orientation end_heading{};
        double achieved_distance_cm = 0.0;
        bool made_progress = false;
        bool reached_target = false;
    };

    // planLeg is the SOLE command factory: every movement command the
    // algorithm ever emits is born here, chunked to max_advance/max_elevate/
    // max_rotate and validated against isPathSafe per chunk - this is what
    // guarantees the two fatal invariants (never crash, never issue an
    // illegal move; see PLAN.md). Pure prediction, no side effects: rotates
    // to face `target` (horizontal component), advances as far as
    // isPathSafe allows (chunked by max_advance), then - only if the full
    // horizontal gap closed - elevates toward target's height the same way.
    // Stops at the first validation failure; never queues/commits anything
    // itself. Always live-safety-checked (the safe-graph design means this
    // should essentially always succeed in one shot, since every waypoint
    // was already proven reachable when the route was chosen).
    [[nodiscard]] LegPlan planLeg(const Position3D& start, const Orientation& start_heading,
                                  const Position3D& target) const;

    // One node in a raw safe-graph path (see findNextVantage): a grid cell
    // index on output_map_'s offset-anchored grid (see cellIndex/cellCenter).
    struct PathStep {
        std::array<long, 3> index{};
    };

    // BFS over the "safe graph": cells where isPositionSafe(cellCenter)
    // holds (a drone centered there is provably clear). A *candidate*
    // vantage is a reached safe cell (other than the drone's own starting
    // cell - routing to yourself is never meaningful; see nextStep's
    // bootstrap/boxed-in handling for that case) that is not yet in
    // scanned_from_ and has at least one neighbor that's unsafe specifically
    // because of still-Unmapped territory (found via nearestUnsafeCell, not
    // raw voxel adjacency - isPositionSafe's check_r buffer means the safe
    // region always ends strictly short of any Unmapped cell, so "safe cell
    // directly adjacent to Unmapped" is never satisfiable). It's *eligible*
    // if at least kMinUnmappedForVantage Unmapped cells lie within lidar
    // range of it (countUnmappedWithinRange - a cheap count, deliberately
    // not an occlusion-aware raycast). Among eligible candidates, picks the
    // one minimizing path distance plus a turn-angle penalty (damps
    // zigzagging - see kZigzagTurnPenaltyCmPerDeg). Returns the actual
    // discovered route (collapsed to maximal straight-line waypoints), or
    // std::nullopt if no eligible candidate is reachable - callers must NOT
    // treat that as "done": it can also mean "surrounded by unknown, need
    // to sweep in place first" (see nextStep).
    [[nodiscard]] std::optional<std::vector<Waypoint>> findNextVantage(const Position3D& from,
                                                                        const Orientation& heading) const;

    // Counts Unmapped cells (within output_map_'s own bounds) within lidar
    // range of `from` - used only for vantage eligibility, see
    // findNextVantage. Not occlusion-aware (a cheap, deliberate
    // simplification - see PLAN.md). Returns early once the count reaches
    // kMinUnmappedForVantage, since callers only ever compare against that
    // threshold.
    [[nodiscard]] long countUnmappedWithinRange(const Position3D& from) const;

    // Merges consecutive same-direction grid steps in a raw safe-graph path
    // into maximal straight-line waypoints (a new waypoint only where
    // direction changes), so a long straight corridor collapses to its two
    // endpoints instead of one waypoint per grid cell.
    [[nodiscard]] std::vector<Waypoint> collapseToMaximalWaypoints(
        const std::vector<PathStep>& raw_path) const;

    // Full mission-bounds sweep of output_map_ for any remaining Unmapped
    // voxel - only called once no vantage can be found and the drone's
    // current cell is already scanned, to classify Finished vs
    // FinishedWithUnmappableVoxels.
    [[nodiscard]] bool anyUnmappedVoxelRemains() const;

    // Shared offset-anchored grid helpers (output_map_'s own grid - the only
    // grid this class uses now, purely for target-selection reads, never
    // for movement/collision decisions).
    [[nodiscard]] std::array<long, 3> cellIndex(const Position3D& pos) const;
    [[nodiscard]] Position3D cellCenter(const std::array<long, 3>& index) const;

    // TEMP (debugging aid, not part of the design): writes the current
    // output_map_ state as a numbered .npy snapshot plus an index.jsonl
    // entry - a no-op unless MAPPING_DEBUG_SNAPSHOTS names a directory. Lets
    // scripts/snapshots_to_viewer.py render a step-by-step GUI of a run.
    mutable std::size_t snapshot_counter_ = 0;
    void dumpDebugSnapshot(std::size_t step_index, const Position3D& drone_pos) const;
};

} // namespace drone_mapper
