# Drone Mapper Simulator — Assignment 2

Advanced Topics in Programming, TAU 2026B.

**Authors:**
- Gal Avidor (209668425)
- Raz Rader (323818526)

## Overview

A drone mapping simulator: a virtual drone equipped with a LiDAR sensor explores
a hidden voxel map it cannot see directly, building up its own belief map by
scanning as it moves. Runs are driven by YAML configuration (simulation,
mission, drone, and lidar configs, expanded as a cartesian product by a
composition file), and each run is scored by comparing the drone's final
belief map against the hidden ground-truth map.

See `docs/HLD.pdf` for the full design (class diagram, sequence diagrams,
and the key design decisions below).

## Project Structure

```text
include/drone_mapper/       Public interfaces, data types, and implementations
src/                        Component implementations and executable entry points
tests/components/           Component-level GTest suites (one per mandatory component)
tests/integration/          End-to-end integration tests
inputs/                     Example simulation/mission/drone/lidar configs and maps
data_maps/                  Example NumPy voxel maps
docs/                       HLD (design document)
scripts/                    Bonus: .npy voxel-map visualization utility (see bonus.txt)
CMakeLists.txt              CMake build configuration
vcpkg.json                  Dependency list
```

## Building

```bash
cmake --preset default
cmake --build build -- -j1
```

Build targets: `drone_mapper_simulation`, `maps_comparison`, `drone_mapper_simulation_test`, `example_yml`.

Compiles cleanly with `g++ -std=c++20 -Wall -Wextra -Werror -pedantic` (the flags CMake already applies).

## Running

### Simulator

```bash
./build/drone_mapper_simulation [<composition.yaml>] [<output_path>]
```

- `<composition.yaml>` (default: `simulation.yaml` in the current directory) is a top-level
  composition file listing simulation, mission, drone, and lidar config files; the simulator
  runs every combination (cartesian product) of the listed configs. Paths referenced inside
  a composition file (map files, mission/drone/lidar configs) resolve relative to the
  composition file's own directory, regardless of which file references them.
- `<output_path>` (default: current directory) is where results are written:
  - `simulation_output.yaml`: a report with one entry per run (configs used, mission
    status/steps/errors, resolution-request status, output map path, and the 0–100
    similarity score against the hidden map).
  - `output_results/`: one `.npy` voxel file per run holding the drone's final belief map,
    plus `errors.log` recording any mission-level or setup errors as they occur.

### Map comparison

```bash
./build/maps_comparison <origin_map> <target_map> [comparison_config=<path>]
```

Prints a single similarity score (0–100) to stdout, or `-1` on error (with a message on
stderr). Without `comparison_config`, both maps are assumed to share a 1cm resolution and
zero offset. The optional config can give each map its own offset/boundaries; both maps
must still share the same resolution (an explicit requirement, not a bonus feature here).

### Tests

```bash
./build/drone_mapper_simulation_test
```

Run a single component's suite with `--gtest_filter=<Component>.*`, e.g.
`--gtest_filter=MappingAlgorithm.*`. Component suites: `SimulationManager`, `SimulationRun`,
`MissionControl`, `DroneControl`, `MappingAlgorithm`, `MockLidar`, `MockGPS`, `MockMovement`,
`MapsComparison`, `YamlParser`, `ComparisonConfigParser`, `SimulationRunFactory`, plus
`GreedyMappingAlgorithm`/`SimpleFrontierMappingAlgorithm` (alternate algorithms, not wired
into the production factory) and `Integration` (end-to-end scenarios).

## Design Notes

- The mapping algorithm (`MappingAlgorithmImpl`) only ever plans movement through cells it
  can prove are safe from its own belief map, using the same continuous collision geometry
  `MockMovement` uses to enforce real movement — so the algorithm's belief about safety can
  never diverge from what the simulator actually allows.
- The output map's resolution is only ever accepted if it exactly matches the hidden map's
  own resolution; other requests fall back to the hidden map's resolution and are reported
  as `Ignored`/`IgnoredTooSmall`. See `docs/HLD.pdf`'s "Implemented Components" section for
  the full reasoning.
- An invalid initial drone spawn position (one that geometrically collides with the hidden
  map) is rejected before a run starts, rather than surfacing as a confusing failure mid-run.

See `docs/HLD.pdf` for full details, and `bonus.txt` for claimed bonus features.
