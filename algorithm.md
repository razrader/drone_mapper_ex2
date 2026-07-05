# MappingAlgorithmImpl — the drone mapping algorithm

Describes the current, as-implemented behavior of `MappingAlgorithmImpl`
(`include/drone_mapper/MappingAlgorithmImpl.h`, `src/MappingAlgorithmImpl.cpp`).
For historical design iterations, see `PLAN.md`.

## Design in one line

BFS to the nearest reachable grid cell that borders real unknown territory
*and* has enough of it nearby to be worth a stop; walk straight there one
axis at a time; sweep; repeat. No cost-function tie-break, no persistent
route memory beyond the frontier set itself — every decision reconsiders the
current belief map.

## What it has to work with

`nextStep(state, latest_scan)` is called once per simulated step.
`latest_scan` is always `nullptr` here — the algorithm derives everything
from `output_map_` (`const IMap3D&`, the belief map), which already has
every scan observation applied by the time `nextStep` runs again. It cannot
see the hidden ground-truth map and cannot write to `output_map_` itself.

Returns exactly one `MappingStepCommand`: a movement command
(rotate/advance/elevate), a scan command, or a terminal status
(`Finished`/`FinishedWithUnmappableVoxels`).

## The two fatal invariants

1. **Never crash** — never issue a movement that would collide, per
   `MockMovement`'s real physics.
2. **Never issue an illegal move** — never exceed `max_rotate`/`max_advance`/
   `max_elevate`.

Every command this class emits is built inline in `nextStep`, validated
against `isPathSafe` before being returned.

## Safety authority (frozen — never modified for any other purpose)

`classifyBlockerNear(center)` / `isPositionSafe(center)` is the single
safety authority: a true continuous sphere-vs-AABB test (`check_r` from
`computeSweepSampling`, sampling-density-aware rather than a flat
`radius + resolution/2`) against `output_map_`. Deliberately kept
**identical** to `MockMovement::checkPointCollision`'s real collision math
(duplicated, not shared — `MockMovement.cpp` is treated as fixed reference
physics, not to be touched) so belief and reality can never diverge. The one
intentional broadening: this class treats `PotentiallyOccupied` and
`Unmapped` as unsafe too (not just `Occupied`/`OutOfBounds`), a cautious
policy toward uncertainty layered on top of the shared geometry.

`isPathSafe(from, to)` samples `classifyBlockerNear` at
`computeSweepSampling`-derived spacing along the segment.

**Self-adjacent-hazard fix:** a lidar beam reporting "too close to measure"
marks its near segment `PotentiallyOccupied`, which can land inside the
drone's own safety margin at its own resting position — without an
exemption, the drone could look permanently unsafe to itself and never move.
`markCurrentPositionBodySafe` records the exact cells the drone's real body
(true radius, no padding) provably overlaps while resting there without a
collision — those cells cannot actually be occupied — and
`classifyBlockerNear` exempts them. Cheaper/more precise than an earlier,
reverted attempt that exempted a wider heuristic zone (which once let a real
collision through).

`known_safe_cells_` memoizes cells `isPositionSafe` already certified
(sound: `Empty` is permanent ground truth, never re-flagged), turning the
frontier BFS's per-cell safety check from `O(check_r^3)` into a cache hit.

## Frontier discovery and routing

Discovery is incremental, not a full BFS re-walk per call:
- **`unexpanded_safe_cells_`** — known-safe cells whose 6 face-neighbors
  haven't been examined yet; each cell pushed once, popped once.
- **`pending_unsafe_neighbors_`** — cells adjacent to a safe cell that
  aren't safe yet; re-examined every `growFrontier()` call since a cell
  blocked only by `Unmapped` territory can become safe once that territory
  is scanned. Always bounded to the explored region's boundary.
- **`frontier_candidates_`** — currently-eligible targets, discovered as
  `growFrontier` promotes cells to safe; lazily re-validated (and dropped
  if stale) by `pickNearestCandidate`, sound because eligibility here is
  monotonic (only ever becomes false, never true again).

A candidate must (a) not already be in `scanned_from_`, (b) `bordersUnmappedFrontier`
— have a face-neighbor that's unsafe *specifically because* it's `Unmapped`
(a real obstacle doesn't count) — since `isPositionSafe`'s margin means a
safe cell can never be directly adjacent to `Unmapped` by raw occupancy, and
(c) `hasEnoughUnmappedNearby` — at least `kMinUnmappedForVantage` `Unmapped`
cells within lidar range, so the BFS doesn't stop at marginal frontiers
constantly.

`findFrontierPath`: prune stale candidates via `pickNearestCandidate`, grow
the frontier if none remain, and if the eligible frontier is genuinely
exhausted, fall back to `findMoppedUpCandidate` — a relaxed scan of
`known_safe_cells_` for *any* unswept cell bordering `Unmapped`, regardless
of how little (cheap, since `known_safe_cells_` is already fully expanded by
that point). Without this fallback, small leftover pockets near e.g. the
mission's height boundary — too small to ever clear the eligibility bar —
would never get visited, and the mission would wrongly conclude
`FinishedWithUnmappableVoxels`.

Once a target is chosen, `routeTo` is a plain BFS purely over
`known_safe_cells_` (no new safety checks needed) to build the route, merged
into maximal straight-line waypoints (`mergeIntoWaypoints`).

## Following a route

`nextStep` walks `current_path_` one waypoint at a time: close the
horizontal gap via real bearing (`bearingTo`, not an assumed cardinal
direction — a route's live leg isn't guaranteed axis-aligned even though
every BFS step is, since the drone isn't guaranteed to start exactly at a
cell center), then the vertical gap, validating each chunk with
`isPathSafe`. If a chunk fails validation (expected rare — the belief map
changed since the route was planned), the route is dropped and the drone
sweeps in place instead of re-searching immediately, since a retry would
deterministically re-fail against an unchanged belief map.

If the drone is horizontally stuck at every heading (commonly: hugging a
mission-boundary edge, where `OutOfBounds` blocks every direction equally),
closing the vertical gap first can unstick it — confirmed via a real
repro (`house_mission_full`/`drone_large` spawning 10cm above the mission
floor never moved without this).

Movement destinations mirror `MockMovement::advance()`/`elevate()`'s exact
formula so predicted points are bit-identical to what will actually execute.

## Scanning

One full sweep fires only on arrival at a chosen vantage, or when
bootstrapping/boxed-in (no eligible frontier and the current cell hasn't
been swept) — never at incidental route waypoints. `scan_directions_` is
sized to the lidar's actual FOV (`buildScanDirections`): horizontal count
picks the tighter of two constraints (FOV overlap at `z_min`, resolution
coverage at `z_max`), at three fixed altitude bands (`-45°, 0°, +45°`).
`scanned_from_` records swept cells, guaranteeing each is used as a vantage
at most once (also what makes the mission provably finite).

## Termination

`Finished`/`FinishedWithUnmappableVoxels` once `findFrontierPath` finds
nothing reachable *and* the current cell is already swept. The distinction
(`anyUnmappedVoxelRemains`, a full mission-bounds scan) is whether any
`Unmapped` voxel exists anywhere at all.

## Debug tooling (env-var gated, zero cost when unset)

- `MAPPING_DEBUG_SNAPSHOTS=<dir>` — dumps `output_map_` as `.npy` on every
  `nextStep()` call, plus an `index.jsonl` line (position, offset,
  resolution, drone radius). No external viewer ships with this repo;
  the dump format is a flat `.npy` u1 array per snapshot.

## Known limitations

- **Coverage gap near the mission's own height boundary.** A cell at the
  very top/bottom of the mission bounds needs its `check_r` margin to
  extend past that boundary to be certified safe, but past-boundary space
  is `OutOfBounds` (treated as unsafe) — so the top layer can never be
  certified safe, a physical consequence of the safety authority, not a
  bug. The layer just below it is reachable but visited less than open
  floor space, since the eligibility/routing cost has no notion of "value"
  and a vertical candidate is always at least as costly as a horizontal
  one when floor space remains. Several fixes (density gating, cost-per-value
  ratio, two-pass search) were tried and reverted — see `PLAN.md`.
- **No occlusion awareness in `hasEnoughUnmappedNearby`.** A raw count of
  `Unmapped` cells within lidar range, not a raycast — can't distinguish a
  visible pocket from one hidden behind a wall. Deliberate simplicity
  tradeoff.
- **No movement-based map inference.** A voxel the drone flies through is
  provably `Empty`, but only scans write to `output_map_`. Not implemented:
  under strict safe-graph routing the drone never flies within `radius` of
  an `Unmapped` cell, so a swept-volume fill would be a geometric no-op.
- `kMinUnmappedForVantage = 5` is a heuristic, not derived/tuned.
