# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build Commands

```bash
cmake --preset default          # Configure (first time or after CMake changes)
cmake --build build -- -j1      # Build (always use -j1 unless told otherwise)
cmake --preset default -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  # Regenerate compile_commands.json for clangd
```

Build targets: `drone_mapper_simulation`, `maps_comparison`, `example_yml`

## Run Commands

```bash
./build/drone_mapper_simulation [<simulation.yaml>] [<output_path>]
./build/maps_comparison <origin_map> <target_map> [comparison_config=<path>]
```

## Architecture

This is a drone mapping simulator for a TAU university assignment (Advanced Topics 2026B, Assignment 2). The skeleton provides interfaces and stubs — most implementations need to be filled in. `MockLidar` is the only provided implementation to keep as-is.

**Namespace:** Everything lives under `drone_mapper::`. Types are in `drone_mapper::types::`.

**Physical units:** The project uses `mp-units` for type-safe quantities. Lengths use `cm`, angles use `deg`. Custom quantity specs (`x_extent`, `y_extent`, `z_extent`, `horizontal_angle`, `altitude_angle`) prevent accidental mixing of axes/angle types. See `include/drone_mapper/Units.h`.

**Dependency injection pattern:** Components are wired via interfaces (`I*` headers). `SimulationRunFactoryImpl` constructs the full object graph for each run, transferring ownership to `SimulationRunImpl`. Runtime components hold references (not owning pointers) to shared dependencies.

**Key flow:** `main` → `SimulationManager::run()` expands cartesian product of configs → `ISimulationRunFactory::create()` builds each run → `SimulationRunImpl::run()` → `MissionControlImpl::runMission()` loops `DroneControlImpl::step()`.

**Maps:** `.npy` files loaded via TinyNPY. `IMap3D` is read-only (hidden map), `IMutableMap3D` adds mutation/save (output map). `Map3DImpl` implements both. `MapConfig` bundles boundaries, offset, and resolution.

## Dependencies (via vcpkg)

- `mp-units` — physical units library (C++20)
- `yaml-cpp` — YAML parsing (linked in `example_yml`; uncomment in CMakeLists.txt when used in main lib)
- `tinynpy` — NumPy `.npy` file I/O
- `gtest` — Google Test

## Branch Strategy

- `main` — clean skeleton copy
- `dev` — working branch

## Key Files

- `docs/HLD.md` — detailed class diagram, sequence diagrams, and stub boundaries
- `include/drone_mapper/types/` — all data types split by domain (Drone, Lidar, Map, Mission, Simulation)
- `cpp_yaml_example/` — reference example for yaml-cpp usage
- `data_maps/` — test `.npy` voxel maps and benchmark `.cw` file

## Rules

- **Never change existing function/method signatures or class fields.** If a signature or field seems wrong or problematic, flag it to the user first before making any change.

## Design Notes

- **ErrorLogger is a class, not a free function:** It owns the `ofstream` lifetime — the file stays open across all simulation runs, avoiding reopen overhead per log call. Created locally in `SimulationManager::run()` to avoid threading a logger through existing signatures. Two logging sites: (1) after successful runs, iterates `MissionRunResult::errors` for mission-level failures; (2) in the catch block for factory/run exceptions.
- **maps_comparison_main shared config:** Both origin and target maps use the same resolution and offset because `MapsComparison::compare()` iterates voxels using the origin map's config — mismatched configs would produce meaningless scores. The optional `comparison_config=<path>` YAML overrides the defaults (1 cm resolution, zero offset).
- **MockMappingAlgorithm vs MappingAlgorithmImpl:** `MockMappingAlgorithm` is a deterministic 10-step mock (advance → scan → rotate cycle) used only for integration testing. The real algorithm stub is in `MappingAlgorithmImpl.h/.cpp` — that is where the actual mapping logic should be implemented. The factory currently uses `MappingAlgorithmImpl`; swap to `MockMappingAlgorithm` in tests only.

## Known Concerns

- **Movement-based map inference:** When the drone moves through a voxel and survives, that voxel is provably empty — but nothing currently writes this to the output map. Only scans update the map. This is a potential enhancement. See PLAN.md "Design Decisions".
- **Resolution mismatch:** If output map resolution differs from hidden map resolution, mapping quality degrades. Coarser output loses detail; finer output leaves many voxels Unmapped (scans can't reach every sub-voxel). Movement-based inference would help but is not implemented. See PLAN.md "Design Decisions".
- **MapsComparison BFS reachability:** Unmapped voxels that are unreachable by the drone (behind walls) unfairly penalize the score. A BFS from the drone's start position would identify unreachable voxels and exclude them, but `compare()` doesn't receive start position — signature limitation. See PLAN.md "BFS reachability scoring".
- **Output resolution denial:** Factory denies output resolution finer than truth map (`IgnoredTooSmall`) or producing >10M voxels (throws). Falls back to truth map resolution. 10M threshold is provisional. See PLAN.md "Output resolution denial policy".

## Compiler Settings

C++20 with `-Wall -Wextra -Werror -pedantic`. All warnings are errors.
