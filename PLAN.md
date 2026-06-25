# Implementation Plan: Drone Mapper Ex2 (Everything Except Algorithm)

## Context

TAU university assignment (Advanced Topics 2026B, Assignment 2). The skeleton provides interfaces and stubs. We implement all components except `MappingAlgorithmImpl`, which will be done separately.

**Already complete (don't touch):** MockLidar, MockGPS, ScanResultToVoxels.

**Deadline:** July 1st, 2026.

---

## Progress Tracker

| #  | Phase                              | Status      | Notes |
|----|-------------------------------------|-------------|-------|
| 1  | Map3DImpl — Foundation             | DONE        |       |
| 2  | MockMovement — Advance & Elevate   | DONE        |       |
| 3  | DroneControlImpl — Step Logic      | DONE        |       |
| 4  | MissionControlImpl — Mission Loop  | DONE        |       |
| 5  | MapsComparison — Scoring           | DONE        |       |
| 6  | SimulationRunImpl — Orchestration  | DONE        |       |
| 7  | SimulationManager — Metadata       | DONE        |       |
| 8  | SimulationRunFactoryImpl — Real Maps| DONE        |       |
| 9  | YAML Parsing                       | DONE        |       |
| 10 | YAML Score Report Output           | DONE        |       |
| 11 | Error Logging                      | DONE        |       |
| 12 | maps_comparison_main               | DONE        |       |
| 13 | Tests                              | NOT STARTED |       |

---

## Detailed Log

Use this section to record what was done, decisions made, issues hit, and anything relevant as we go.

### Phase 1 Log
```
DONE - Map3DImpl implemented.
- worldToVoxel helper: converts Position3D to size_t indices via (pos - offset) / resolution.
  Must only be called after isInBounds() confirms position is valid.
- atVoxel: checks isInBounds first (semantic), then Shape() as safety net.
  Reads as int8_t, maps all 5 VoxelOccupancy values via switch. Throws on unknown values.
- isInBounds: checks against MapConfig boundaries (not array Shape).
- set: same isInBounds + Shape() guard pattern, writes uint8 to NpyArray.
- save: uses NpyArray::SaveNPY instead of empty ofstream.
- Axis convention confirmed: shape[0]=X, shape[1]=Y, shape[2]=Z, C row-major.
- Works for both hidden map (read-only ground truth) and output map (partial drone map).
- Verified with data_maps/single_voxel_x2_y4_z2.npy — all assertions passed.
- Note: data_maps/two_full_x_planes_plus_upper_pattern.npy has value 9 which will throw.
```

### Phase 2 Log
```
DONE - MockMovement implemented.
- Removed old single-arg constructor. New constructor takes MockGPS&, const IMap3D& (hidden map), DroneConfigData.
- hidden_map_ stored as reference (not pointer) since the old constructor was removed.
- advance(distance): computes new x,y via cos/sin of GPS heading * distance. Checks collision, updates GPS.
- elevate(distance): adds distance to z. Checks collision, updates GPS.
- rotate(): unchanged skeleton logic, just moved to implemented section.
- checkCollision helper: iterates all voxels within drone sphere (radius + half voxel margin) at destination.
  Returns descriptive string: "hit occupied voxel at (x,y,z)" or "out of bounds at (x,y,z)".
  Half-voxel expansion ensures voxels partially intersecting the sphere are caught.
- MovementResult messages distinguish collision type and include coordinates — usable for error logging (Phase 11).
- Collision detection is in MockMovement (simulated physics), not DroneControlImpl (onboard software).
  DroneControlImpl has no access to hidden map and shouldn't know real obstacle positions.
- Factory updated: SimulationRunFactoryImpl passes *hidden_map and drone config to MockMovement constructor.
- Decision: out-of-bounds movement treated same as collision (drone crashed).
- Decision: only destination checked, not path between old and new position.
```

### Phase 3 Log
```
DONE - DroneControlImpl::step() implemented.
- Skeleton code (constructor, state()) moved above separator, step() implemented below.
- step() flow: build state → ask algorithm → check finished → validate + execute movement → execute scan → increment.
- Movement validation: checks angle/distance against drone_.max_rotate/max_advance/max_elevate before calling movement_.
- Movement dispatch: switch on MovementCommandType (Rotate/Advance/Elevate/Hover).
- Scan: calls lidar_.scan() then ScanResultToVoxels::applyToMap() to write results into output map.
- Movement always executes before scan (per HLD rule).
- latest_scan always passed as nullptr to algorithm — see Design Decisions section.
  Algorithm can read scan results from output map. May change later if raw precision needed.
- No header changes needed — no new members added.
```

### Phase 4 Log
```
DONE - MissionControlImpl::runMission() implemented.
- Loop calls drone_control_.step() until Completed, Error, or steps >= max_steps.
- On Error: records ErrorRef with code "DRONE_STEP_ERROR" and drone's message, breaks.
- On Completed: breaks (algorithm finished normally).
- On budget exhaustion: status set to MaxSteps after loop.
- Output map saved regardless of outcome (even on error — preserves partial mapping).
- No header changes needed.
```

### Phase 5 Log
```
DONE - MapsComparison::compare() implemented.
- Iterates all voxel positions in origin's bounded region, stepping by origin's resolution.
- For each position: reads origin and target voxel via atVoxel().
- OutOfBounds in either map → skip (not counted).
- Exact match (same VoxelOccupancy) → match. Anything else → mismatch.
  This means Unmapped and PotentiallyOccupied count as mismatches against Occupied/Empty.
- Score = (matches / total) * 100.0. Empty map → 100.0.
- Handles multiple targets (one score per target).
- Resolution mismatch handled implicitly: atVoxel() converts world position to each map's own grid.
- No header changes needed.
- LIMITATION: Unmapped voxels that are unreachable by the drone (e.g., behind walls)
  should ideally not penalize the score. See Design Decisions "BFS reachability scoring".
```

### Phase 6 Log
```
DONE - SimulationRunImpl::run() implemented.
- Calls mission_control_->runMission() to execute the drone loop.
- Calls MapsComparison::compare(*hidden_map_, {output_map_.get()}) to score.
- Assembles SimulationResult with configs, mission result, score, output path, output map config.
- ResolutionRequestStatus defaults to Accepted — real logic belongs in factory (Phase 8).
- No header changes needed.
```

### Phase 7 Log
```
DONE - SimulationManager::run() metadata and error handling implemented.
- Replaced stub metadata: generated_at_utc (ISO 8601 via gmtime_r), metric "output_map_accuracy",
  score_range {0.0, 100.0}, error_score -1.
- Wrapped run->run() in try-catch: on std::exception, pushes SimulationResult with score -1
  and ErrorRef with code "SIMULATION_RUN_EXCEPTION".
- Errors captured in-memory only. Immediate flush-to-disk belongs to Phase 11 (Error Logger).
- No header changes needed.
```

### Phase 8 Log
```
DONE - SimulationRunFactoryImpl::create() implemented with real map loading.
- Hidden map: loads .npy via NpyArray::LoadNPY(), builds MapConfig from simulation offset + shape * resolution.
- Output map: creates NpyArray with shape computed from mission_bounds / output_resolution.
  Type 'u' (unsigned), word size 1, matching truth map format. Filled with Unmapped (0xFF = -1 as int8).
- Resolution denial logic:
  (1) If requested resolution < truth map resolution → fall back to truth resolution (IgnoredTooSmall).
  (2) If voxel count > 10M → throw (too large to run in reasonable time).
  Factor <= 0 also triggers fallback.
- ResolutionRequestStatus inferred in SimulationRunImpl::run() by comparing actual output resolution
  against requested. No header changes needed.
- Output filename derived from configs: output_<map_stem>_res<res>_steps<n>_r<radius>_lr<lidar_z_max>.npy.
- Output map offset set to (min_x, min_y, min_height) from mission bounds.
- No header changes needed.
```

### Phase 9 Log
```
DONE - YAML parsing implemented.
- Created include/drone_mapper/io/YamlParser.h and src/io/YamlParser.cpp.
- Static methods: loadComposition, loadSimulationConfig, loadMissionConfig, loadDroneConfig, loadLidarConfig.
- Composition file loads all referenced config files recursively; paths resolve relative to parent file.
- dimensions_cm (diameter) divided by 2 for DroneConfigData::radius.
- output_mapping_resolution_factor defaults to 1 if missing from YAML.
- map_axes_offset parsed under root (not under simulation_config), matching assignment spec.
- map_filename in simulation config resolves relative to the simulation config file's directory.
- CMakeLists.txt: uncommented yaml-cpp::yaml-cpp, added src/io/YamlParser.cpp to library sources.
- Updated main() to use YamlParser::loadComposition() instead of hardcoded data.
- Errors throw std::runtime_error (caught by SimulationManager's try-catch for per-run errors).
- Test configs created in test_configs/ directory. Smoke test passed: 1 run completed.
- No header changes to existing types.
```

### Phase 10 Log
```
Created YamlReportWriter (header + cpp) using YAML::Emitter.
- Flat results list: no re-grouping needed; each run emits its simulation/mission config inline.
- Summary section: total/scored/error counts, average/min/max scores (error runs excluded).
- Per-run fields: map_filename, resolution, initial position/angle, mission params,
  resolution_request_status, output_map_file, output_map_resolution, score, mission_results
  (with status, steps, and errors if any).
- val() helper extracts numeric value from mp-units quantities.
- Updated main to call YamlReportWriter::write() → writes simulation_output.yaml to output_path.
- Added src/io/YamlReportWriter.cpp to CMakeLists.txt.
- Build clean, smoke test: report written with correct structure.
```

### Phase 11 Log
```
DONE - ErrorLogger implemented, integrated into SimulationManager.
- ErrorLogger class: opens file in append mode, log() writes timestamped "[CODE] message" lines, flushes immediately.
- No signature changes — logger is created locally inside SimulationManager::run().
- Logs in two places: (1) catch block for run exceptions, (2) after each successful run, iterates mission_results for any ErrorRef entries.
- All errors go to output_path/errors.log.
- New files: include/drone_mapper/ErrorLogger.h, src/ErrorLogger.cpp.
- Added src/ErrorLogger.cpp to CMakeLists.txt.
```

### Phase 12 Log
```
Implemented maps_comparison_main.cpp:
- Loads two .npy files via TinyNPY, builds Map3DImpl instances
- Optional comparison_config=<path> arg parses YAML for resolution_cm and offset
- Defaults: 1 cm resolution, zero offset
- Calls MapsComparison::compare(), prints score to stdout
- On error: prints -1 to stdout, message to stderr, exits 1
- Tested: identical maps → 100, different maps → 98.4, missing file → -1 + error
```

### MockMappingAlgorithm (pre-Phase 13)
```
Added MockMappingAlgorithm for integration testing (NOT the real algorithm):
- MockMappingAlgorithm.h + MockMappingAlgorithm.cpp — new files
- Deterministic 10-step cycle: advance (half max_advance) → scan (downward) → rotate (quarter max_rotate)
- Finishes after 10 steps with AlgorithmStatus::Finished
- Exercises movement, scanning, and rotation so all pipeline components are tested
- The real algorithm stub remains in MappingAlgorithmImpl.h/.cpp — untouched
- Factory still uses MappingAlgorithmImpl; tests should swap to MockMappingAlgorithm
- Added to CMakeLists.txt sources
```

### Phase 13 Log
```
(not started)
```

---

## Phase 1: Map3DImpl — Foundation

**Why first:** Everything depends on working map lookups. ScanResultToVoxels calls `isInBounds`, `atVoxel`, `set`. MockLidar calls `atVoxel`. MapsComparison iterates maps.

**Files:** `src/Map3DImpl.cpp`

**Implement:**
- `atVoxel(pos)` — subtract offset, divide by resolution to get voxel indices, look up in NpyArray. Return appropriate VoxelOccupancy (cast from int8). Out-of-array-bounds → OutOfBounds.
- `isInBounds(pos)` — check pos against `config_.boundaries` (min/max for x, y, z).
- `set(pos, value)` — reverse coordinate conversion, write int8 to NpyArray.
- `save(path)` — use TinyNPY's save API instead of empty ofstream.

**Key detail:** Coordinate conversion is `voxel_idx = (world_pos - offset) / resolution`. Need to figure out TinyNPY's axis convention by inspecting the test `.npy` files and how MockLidar uses the map.

**Verify:** Load `data_maps/single_voxel_x2_y4_z2.npy`, check that `atVoxel` returns Occupied at the expected position.

---

## Phase 2: MockMovement — Advance & Elevate

**Why now:** DroneControl needs working movement to test the step loop.

**Files:** `src/MockMovement.cpp`, `include/drone_mapper/MockMovement.h`

**Implement:**
- `advance(distance)` — compute new x,y from current GPS heading + distance using trig (cos/sin). Update GPS position.
- `elevate(distance)` — update GPS z position (can be negative).
- Add collision detection: check if drone sphere (radius from DroneConfigData) would overlap occupied voxels at the destination.

**Constructor change:** Need to add `const IMap3D& hidden_map` and `types::DroneConfigData drone_config` parameters for collision checking.

**Ripple effect:** Update `SimulationRunFactoryImpl::create()` to pass hidden map and drone config to MockMovement constructor.

**Verify:** Advance from origin heading east → x increases. Elevate → z changes. Collision with occupied voxel → failure result.

---

## Phase 3: DroneControlImpl — Step Logic

**Files:** `src/DroneControlImpl.cpp`, `include/drone_mapper/DroneControlImpl.h`

**Add member:** `std::optional<types::LidarScanResult> latest_scan_`

**Implement `step()`:**
1. Build `DroneState` from `gps_.position()`, `gps_.heading()`, `step_index_`
2. Call `mapping_algorithm_.nextStep(state, latest_scan_ ? &*latest_scan_ : nullptr)`
3. If algorithm status is Finished/FinishedWithUnmappableVoxels → return `{Completed, ""}`
4. If movement command exists → execute via `movement_` (rotate/advance/elevate based on type)
5. If movement fails → return `{Error, message}`
6. If scan orientation exists → call `lidar_.scan()` → call `ScanResultToVoxels::applyToMap()` → store as `latest_scan_`
7. Increment `step_index_`, return `{Continue, ""}`

**Key rule from HLD:** If both movement and scan requested, movement first, then scan from updated position.

---

## Phase 4: MissionControlImpl — Mission Loop

**Files:** `src/MissionControlImpl.cpp`

**Implement `runMission()`:**
1. Loop: check `steps >= mission_.max_steps` → break with MaxSteps
2. Call `drone_control_.step()`
3. If Error → record ErrorRef, break
4. If Completed → break
5. Increment steps
6. After loop: `output_map_.save(output_map_file_)`
7. Return `MissionRunResult{status, steps, errors}`

**Small scope** — just a loop with status checks.

---

## Phase 5: MapsComparison — Scoring

**Files:** `src/MapsComparison.cpp`

**Implement `compare(origin, targets)`:**
- Iterate all voxel positions within origin's bounded region (step by resolution)
- For each target: count matching vs total voxels
- Score = (matches / total) * 100.0
- Must satisfy: identical=100, similar≈100, very different≈0

**Design decision:** How to handle Unmapped in target (drone didn't reach that area). Probably count as mismatch but with partial penalty, not full.

---

## Phase 6: SimulationRunImpl — Run Orchestration

**Files:** `src/SimulationRunImpl.cpp`

**Implement `run()`:**
1. Call `mission_control_->runMission()`
2. Call `MapsComparison::compare(*hidden_map_, {output_map_.get()})` — need to cast `IMutableMap3D*` to `IMap3D*`
3. Determine `ResolutionRequestStatus` based on `mission_config_.output_mapping_resolution_factor`
4. Build and return `SimulationResult` with all fields

---

## Phase 7: SimulationManager — Metadata + Error Handling

**Files:** `src/SimulationManager.cpp`

**Changes:**
- Replace `"stub"` in report with: `generated_at_utc` = ISO 8601 timestamp, `metric` = `"output_map_accuracy"`, `score_range` = `{0.0, 100.0}`
- Wrap `run->run()` in try-catch: on exception, push a `SimulationResult` with score -1 and error ref
- NOTE: Errors are captured in-memory only (stored in the report). Immediate flush-to-disk logging belongs to Phase 11 (Error Logger), which would inject a logger into SimulationManager and call it in the catch block.

---

## Phase 8: SimulationRunFactoryImpl — Real Map Loading

**Files:** `src/SimulationRunFactoryImpl.cpp`

**Changes:**
- Load hidden map `.npy` via TinyNPY from `simulation.map_filename`
- Build proper `MapConfig` for hidden map (resolution from config, offset from config, boundaries from array shape)
- Create output map with correct dimensions based on mission boundaries and GPS resolution
- Initialize output map voxels to Unmapped (-1)
- Generate unique output filenames per run (not `"output_map_stub.npy"`)
- Pass hidden map + drone config to MockMovement (Phase 2)

---

## Phase 9: YAML Parsing

**New files:** `include/drone_mapper/io/YamlParser.h`, `src/io/YamlParser.cpp`

**Implement parsing for:** composition file, simulation config, mission config, drone config, lidar config, comparison config.

**CMakeLists.txt:** Uncomment `yaml-cpp::yaml-cpp` in `target_link_libraries`, add new source file.

**Update `drone_mapper_simulation_main.cpp`:** Replace hardcoded composition with `YamlParser::loadComposition()`.

**Key detail:** `drone_config.dimensions_cm` in YAML is diameter → divide by 2 for `DroneConfigData::radius`.

---

## Phase 10: YAML Score Report Output

**New files:** `include/drone_mapper/io/YamlReportWriter.h`, `src/io/YamlReportWriter.cpp`

**Implement:** Takes `SimulationManagerReport` → writes hierarchical `simulation_output.yaml`. Must re-group the flat runs vector by simulation config, then by mission config, to match the assignment's nested format. Include summary section (total/scored/error runs, average/min/max scores).

---

## Phase 11: Error Logging

**New files:** `include/drone_mapper/ErrorLogger.h`, `src/ErrorLogger.cpp`

**Implement:** Simple logger that opens a file in `output_results/`, writes + flushes immediately on each `log()` call. Integrate into components that can error (movement, drone control, mission control, simulation manager, factory). In particular, SimulationManager's catch block (Phase 7) should call the logger to flush errors to disk immediately — currently errors are only captured in-memory in the report.

---

## Phase 12: maps_comparison_main

**Files:** `src/maps_comparison_main.cpp`

**Implement:** Load two `.npy` files, optionally parse comparison config YAML, create Map3DImpl instances, call `MapsComparison::compare()`, print score to stdout. On error: print -1 to stdout, message to stderr.

---

## Phase 13: Tests

**New directories:** `tests/components/`, `tests/integration/`

**Test files (7 component + 1 integration):**
- `tests/components/SimulationManagerTest.cpp` — mock factory, verify cartesian product, error handling
- `tests/components/SimulationRunTest.cpp` — also tests MockGPS, MockMovement
- `tests/components/MissionControlTest.cpp` — mock drone control, verify step loop, max_steps
- `tests/components/DroneControlTest.cpp` — mock algorithm/lidar/movement, verify step orchestration
- `tests/components/MappingAlgorithmTest.cpp` — minimal (stub algorithm)
- `tests/components/MockLidarTest.cpp` — use small test maps, verify hits/misses
- `tests/components/MapsComparisonTest.cpp` — identical=100, different≈0
- `tests/integration/IntegrationTest.cpp` — full flow with real + mock algorithm

**CMakeLists.txt:** Add `drone_mapper_simulation_test` target, link gtest/gmock.

**Test naming:** `TEST(SimulationManager, ...)`, `TEST(Integration, ...)` etc. to support required `--gtest_filter` patterns.

---

## Design Decisions

### latest_scan_ in DroneControlImpl — MIGHT CHANGE
The algorithm receives `latest_scan` via `nextStep(state, latest_scan)`. We currently always pass `nullptr` — the algorithm can derive everything it needs from the output map directly. The raw scan data is redundant because `ScanResultToVoxels::applyToMap` already writes all scan observations into the output map before the next `nextStep` call.

However, the interface requires a pointer parameter, and there may be edge cases (e.g., resolution mismatch between output map and hidden map) where raw lidar distances carry more precision than discretized voxels. If needed later, we add a `std::optional<LidarScanResult> latest_scan_` member to DroneControlImpl, store the scan result after each scan, and pass `&*latest_scan_` instead of `nullptr`.

### Movement-based map inference — NOT IMPLEMENTED, POTENTIAL ENHANCEMENT
When the drone moves through a voxel and survives, that voxel is provably empty. Currently nothing updates the output map based on movement — only scans do. The algorithm could benefit from this free information (especially in coarse-resolution output maps where scans leave gaps), but:
- The algorithm has read-only map access (`const IMap3D&`), so it can't write this itself.
- DroneControlImpl could mark the drone's path as Empty after a successful move, but the skeleton doesn't specify this behavior.
- Decision: leave for now. If the algorithm needs it, we revisit.

### BFS reachability scoring in MapsComparison — NOT IMPLEMENTED, SIGNATURE LIMITATION
Ideally, Unmapped voxels in the target map should not all count as mismatches. If a voxel is unreachable by the drone (e.g., behind walls, enclosed spaces the drone can't physically enter), leaving it Unmapped is correct behavior — not a scoring penalty. The right approach would be:
1. BFS from the drone's start position on the origin map, marking all reachable Empty voxels.
2. For each Unmapped target voxel: if the origin voxel is unreachable (or Occupied / PotentiallyOccupied), give full score. Otherwise, count as mismatch.

However, `compare(origin, targets)` doesn't receive the drone's start position or drone radius, so we can't determine reachability. Changing the signature would violate the skeleton contract. If the signature is ever updated to include start position, implement BFS reachability scoring.

### Output resolution denial policy — IMPLEMENTED
The factory denies output resolution requests that would be counterproductive:
1. **Finer than truth map** (`requested < truth_resolution`) → `IgnoredTooSmall`, fall back to truth resolution. Output can never be more accurate than the source data.
2. **Too many voxels** (> 10M) → throws. Prevents unreasonable run times and OOM. Threshold is provisional — adjust after observing real run times.
When denied, the output resolution falls back to the truth map's resolution. The `ResolutionRequestStatus` is inferred in `SimulationRunImpl::run()` by comparing actual output resolution vs requested, avoiding header changes.

### Resolution mismatch implications — AWARENESS NOTE
**Output resolution coarser than hidden map:** One output voxel covers multiple hidden voxels. A scan might mark an output voxel as Occupied, but adjacent hidden voxels (empty) within the same output voxel are lost. Movement safety is still guaranteed — MockMovement checks collisions at hidden map resolution. The algorithm may see a coarser, less accurate picture.

**Output resolution finer than hidden map:** One hidden voxel maps to multiple output voxels. A lidar hit marks one precise output voxel as Occupied, but neighboring output voxels overlapping the same hidden voxel stay Unmapped. The algorithm needs many scans from different angles to fill in the full shape. Some output voxels may be unreachable by any scan angle → `FinishedWithUnmappableVoxels` becomes relevant. Movement-based inference (marking the drone's path as Empty) would help but is not implemented.

---

## Important Notes / Things to Verify

- [ ] Initial drone position (from SimulationConfigData) must be inside the map boundaries. Validate in factory or SimulationRunImpl.
- [ ] Map offset must be consistent with boundaries — offset is array (0,0,0) in world space, boundaries define the mapping area.
- [ ] MovementResult messages include failure type and coordinates — use these for error log output in Phase 11.

---

## Verification Checkpoints

- **After Phase 4:** Build succeeds. Full stub pipeline runs without crashing (algorithm returns empty command → drone step completes immediately → mission ends).
- **After Phase 8:** `./build/drone_mapper_simulation` with hardcoded composition loads real `.npy` maps, runs stub algorithm, produces output map file, prints run count.
- **After Phase 9:** Run with a real YAML composition file instead of hardcoded data.
- **After Phase 13:** `./build/drone_mapper_simulation_test` — all tests pass.
