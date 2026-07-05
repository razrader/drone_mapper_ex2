# Exercise 2 — TA Review Findings

Internal review log. Severity codes reuse `GardingEx1.txt`'s taxonomy
(`e01`-`e23` code quality, `b01`-`b08` build/run).

---

## Resolved

- **[b04][severe] Unreadable nested config file crashed the whole process
  (core dump).** `main()` had no `try/catch` around `YamlParser::loadComposition`,
  so one bad/missing file anywhere in the composition tree aborted the
  binary before any results were written, contradicting the spec's
  "isolate a failing group" rule. **Fixed**: `main()` now catches the
  load exception, logs it, exits non-zero. Regression:
  `Integration.MissingNestedConfigFileDoesNotCrashTheProcess`.
- **[e08][severe] Debug scaffolding left compiled into production**
  (`g_oob_blocker_count` and friends, stderr/JSON dumps in
  `MappingAlgorithmImpl.cpp`, explicitly marked "TEMP, remove before
  finalizing"). **Removed.**
- **[e10][severe] A second, fully independent `IMappingAlgorithm`
  implementation shipped in `src/` purely for benchmarking**
  (`GreedyMappingAlgorithmImpl`), duplicating collision/frontier logic,
  never wired into the factory, with more dedicated tests than the real
  algorithm. **Deleted**, along with `SimpleFrontierMappingAlgorithmImpl`
  (a second benchmark-only implementation whose design was ultimately
  folded into the production `MappingAlgorithmImpl` — see `algorithm.md`).
- **Resolution-policy bug**: any coarser-or-equal output resolution request
  was accepted unconditionally (silently discarding real detail), and any
  finer request was denied outright regardless of cleanliness. **Fixed**:
  never accept coarser-than-truth; accept a finer request only if it evenly
  divides truth resolution within a bounded ratio. See `PLAN.md`.
- **Spawn-safety false positive**: the initial version of
  `SimulationRunFactoryImpl`'s spawn-collision check reused `MockMovement`'s
  swept-path margin, rejecting 12/24 official scenarios (every `drone_large`
  run) that were actually physically fine. **Fixed** with a dedicated
  resting-position check using the drone's true radius alone.
- **README.md was the unmodified skeleton README** (no contributor names,
  no I/O format description, mismatched build commands). **Rewritten.**
- **No `bonus.txt`.** **Added**, covering the `.npy` visualization utility.
- **Output files written flat, not under `output_results/`** as the spec
  requires. **Fixed.**
- **`maps_comparison`'s `comparison_config` format diverged from the spec's
  nested `original`/`target` example** (flat `resolution_cm`/`offset`
  applied to both maps identically, no way to express differing offsets).
  Tracked as a known, deliberate simplification — the spec's own example
  contradicts the premise that differing offsets are meaningless, but
  fixing this is scoped as a stretch item, not required (only differing
  *resolutions* are called out as an optional bonus).

## Open (accepted, not fixed — see relevant doc for detail)

- **[e08] `MockGPS::resolution_` is stored but never read.** `position()`/
  `heading()` return the exact stored value with no quantization —
  `MockGPS` is effectively noiseless regardless of configured resolution.
  Flagged, not changed (changing behavior here would alter existing,
  frozen-signature semantics without a clear spec mandate either way).
- **A single realistic scenario can run for minutes**, compounded by the
  report only being written once after every scenario in a composition
  finishes. Mitigated by algorithm performance fixes (see `PLAN.md`'s
  incremental-frontier note — worst case dropped from 82s to 0.78s on the
  full 24-config matrix) but no incremental report-flushing was added.
- **A real, rare mid-mission `DRONE_STEP_ERROR`** traced to a lidar scan
  misclassifying a genuinely occupied cell as `Empty` in the belief map —
  a pre-existing ray-casting resolution limit, not a divergence bug (see
  `algorithm.md`'s safety-authority section).
- **Coverage gap near the mission's own height boundary** — see
  `algorithm.md`'s "Known limitations".

## Test coverage assessment (Exercise 2 Review Guideline)

Coverage is broad; all required component/`Integration.*` filters are
present and non-empty. `MappingAlgorithmTest.cpp` now has substantially
deeper coverage (config/spawn/topology matrix) than the 3 tests this review
originally flagged as thin relative to the component's complexity.
