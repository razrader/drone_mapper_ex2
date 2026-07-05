# Implementation Plan: Drone Mapper Ex2

## Context

TAU university assignment (Advanced Topics 2026B, Assignment 2). The skeleton
provides interfaces and stubs; this repo implements all of them, including
the real `MappingAlgorithmImpl`.

**Already complete (don't touch):** `MockLidar`.

---

## Status

All infrastructure (`Map3DImpl`, `MockMovement`, `DroneControlImpl`,
`MissionControlImpl`, `MapsComparison`, `SimulationRunImpl`,
`SimulationManager`, `SimulationRunFactoryImpl`, YAML parsing/report writing,
`ErrorLogger`, `maps_comparison_main`) is done and stable.
`MappingAlgorithmImpl` went through a full from-scratch rewrite and several
refinements since — see `algorithm.md` for its current design; this file
keeps only the load-bearing decisions and history below.

---

## Infrastructure notes still relevant today

- **`Map3DImpl::atVoxel` clamps unrecognized raw values `>1` to `Occupied`**,
  rather than throwing. Input maps can use Minecraft/ClassicCube-style
  block-type IDs (the assignment's own "as used by Minecraft" line) —
  confirmed with course staff for the official benchmark map, which contains
  raw values `2, 3, 4, 18, 45`.
- **`map_axes_offset` semantics**: `initial_drone_position` and mission
  `boundaries` are written in the map's *local* frame and translated into
  world coordinates via `world = local + map_axes_offset`
  (`YamlParser.cpp`'s `applyOffset`). The **hidden map's own raw `.npy`
  data needs no offset applied to itself** — it already *is* the native/local
  frame; only external coordinates get shifted to align with it.
  `map_axes_offset` is read nested inside `simulation_config` (matches every
  official `inputs/simulation/*.yaml` fixture).
- **`map_filename` (and other nested composition references) resolve
  relative to the top-level composition file's directory**, not the
  referencing file's own directory.
- **Output resolution policy** (`SimulationRunFactoryImpl::computeOutputResolution`):
  never accepts coarser-than-truth; accepts a finer request only if it evenly
  divides the truth resolution within a bounded ratio (`kMaxFinerFactor = 32`).
  A coarser request would silently discard real detail (multiple truth cells
  collapsed into one, first-scanned wins); a cleanly-dividing finer request
  only splits an already-uniform region, at worst leaving some cells honestly
  `Unmapped`.
- **Known, accepted limitations** (signature constraints, not bugs):
  `DroneControlImpl` always passes `nullptr` for `latest_scan` (the algorithm
  derives everything from the output map); movement never marks the drone's
  own path `Empty` (only scans update the map — see `algorithm.md`'s "Known
  limitations" for why this is a no-op under the current safe-graph design
  anyway); `MapsComparison::compare()` can't do BFS-reachability-aware
  scoring (no drone start position in its signature).

---

## MappingAlgorithmImpl — history (condensed)

Current design: see `algorithm.md`. Below are the milestones that shaped it,
kept for context on *why* certain decisions (safety-geometry choices,
offset/path-resolution fixes) are load-bearing, not because the designs
themselves still exist in code.

- **Early discrete `VoxelCoord`-graph design** — worked but accreted into a
  bloated, hard-to-extend state (grid-vs-continuous-trajectory sync bugs).
  Fully discarded and rewritten from scratch rather than patched further.
- **From-scratch rewrite to continuous-space navigation** — confirmed BFS
  target selection over the belief map, straight-line waypoints, greedy
  ray-march movement with deflection/retry. `house_mission_full`
  31.85%→63.21%.
- **Fixed the real wandering/circling bug**: movement was re-deriving a
  beeline from scratch instead of walking the BFS's actual discovered route.
  `house_mission_full` 63.21%→99.75%.
- **`map_filename` path resolution bug**: official fixtures write paths
  resolvable only relative to the *composition file's* directory, not the
  referencing file's own — fixed via a `(path, base_dir)` overload.
- **`map_axes_offset` applied twice, canceling out**: `buildHiddenMapConfig`
  was applying the offset to the hidden map's own placement *in addition to*
  the existing shift of drone position/mission bounds by the same offset.
  Confirmed via course staff's own map description (documented 4-voxel
  spawn clearance). Fixed: the hidden map's raw `.npy` data needs no offset
  applied to itself.
- **A full target-selection/scanning rework, reverted**: tried a
  safety-standoff vantage design with occlusion-aware scoring; found and
  fixed three real bugs along the way (an unsafe "safe destination," an
  infinite loop, an iteration-cap-driven stall) but the rework's core
  tradeoffs (confirmed-network-priority routing bypassing nearby cheap
  territory; scanning still dominating the step budget) weren't resolved.
  Reverted entirely at user request; lessons folded into the next rewrite.
- **Safe-graph vantage exploration rewrite**: replanned from the two fatal
  invariants (never crash, never issue an illegal move) rather than patching
  further. `isPositionSafe` doing double duty as the routing predicate
  eliminated the old choose-then-reject churn. Verified baseline:
  `house_mission_full` 72.4%, Completed, zero errors.
  - Found and fixed a real bug: the candidacy test asked whether
    `nearestUnsafeCell`'s single (raster-order-nearest, not most-relevant)
    blocker was `Unmapped` — near a mission's height boundary, `OutOfBounds`
    is closer in that fixed scan order than any real `Unmapped` cell, so the
    test silently failed every time in that direction (2056/2056 checked).
  - Three follow-up fix attempts (count-gated detection, two-tier value
    split, two-pass strict/relaxed search) all measured, all reverted — none
    closed the ceiling-coverage gap without regressing elsewhere. Accepted
    as a known limitation (see `algorithm.md`).
  - Separately found: the safe-graph BFS was fully stateless (recomputed
    from scratch per vantage pick), making the full 24-config matrix take
    43 minutes wall-clock. Fixed by making frontier discovery incremental
    (`growFrontier`/`pending_unsafe_neighbors_`/`frontier_candidates_`) —
    this is the design `algorithm.md` documents today.
- **Sampling-density-aware safety margin** (`computeSweepSampling`,
  duplicated identically in `MockMovement.cpp`): replaced the flat
  `check_r = radius + resolution/2` with a formula that scales sample
  spacing to the drone's actual radius, removing an oversized *artificial*
  margin for small drones. `drone_small` on the house map: 73.4%→93.1%.
- **Resting-spawn vs. swept-path safety split**: `SimulationRunFactoryImpl`'s
  spawn validation must use the drone's true radius alone, not
  `MockMovement`'s swept-path margin — reusing the swept formula rejected
  12 of 24 official scenarios (every `drone_large` run) as false positives,
  since the swept margin's inflation exists only to compensate for discrete
  path sampling, which doesn't apply to a resting spawn.
- **Self-adjacent-hazard fix**: a lidar near-field `PotentiallyOccupied`
  reading could land inside the drone's own safety margin at its current
  position, permanently un-safing its own resting spot. Fixed via
  `known_body_safe_cells_`/`markCurrentPositionBodySafe` (exact
  body-overlap proof, not a heuristic zone — an earlier heuristic-zone
  attempt let a real collision through).

---

## Tooling

- `scripts/npy_to_viewer.py` — no-numpy-dependency `.npy` reader and
  self-contained HTML viewer (single-map view, diff-vs-hidden-map view).
  Was previously claimed as a bonus via `bonus.txt`; that claim is currently
  removed pending a decision on whether to re-add it.
