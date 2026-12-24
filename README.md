# N-body gravitational simulator

3D N-body simulator designed to efficiently process large numbers of objects.

## Features
- Octree spatial partitioning
- Barnes-Hut algorithm for reducing computational complexity
- Leapfrog symplectic integrator for minimizing fluctuations in system energy between simulation steps
- Unit system using Earth–Moon distances, Earth masses, and Earth days
- Collision handling models

## Build

### Requirements
- CMake >= 4.0
- A C++20 compiler
- OpenMP (not in use today but soon ...)

### Compile

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target GravitySim -j
```

`Release` is the default build type. The default flags include `-O2 -march=native -flto` (see `CMakeLists.txt`).

### CMake options

- `USE_LINEAR_OCTREE` (default: `OFF`): selects the spatial structure.
  - `OFF` → pointer-based `Octree`
  - `ON`  → `LinearOctree`

```bash
cmake -S . -B build-linear -DCMAKE_BUILD_TYPE=Release -DUSE_LINEAR_OCTREE=ON
cmake --build build-linear --target GravitySim -j
```

Other standard CMake options such as `CMAKE_BUILD_TYPE` (`Release`, `Debug`, `RelWithDebInfo`, `MinSizeRel`) are also supported.

> Note: some simulation parameters are currently code constants (not CMake options), e.g. `CAPACITY` in `src/Physics/spatial_structures/SpatialStructure.h` and Morton resolution in `src/Physics/space_filling_curves/Morton.h`. The `src/GUI/` directory is not part of the current build.

## Simulation units

The simulation uses a normalized unit system (defined in `src/Physics/PhysicsUtils.h`):

| Quantity | Unit / value |
|---|---|
| Mass (`MASS_0`) | 1 Earth mass |
| Distance (`DISTANCE_0`) | 1 Earth–Moon distance |
| Time (`TIME_0`) | 1 day |
| Gravitational constant (`G`) | `0.0524` |
| Time step (`DELTA_TIME`) | `0.001` days (`HALF_DELTA_TIME = 0.0005`) |

## Usage

```bash
./build/GravitySim [options]
```

| Option | Default | Description |
|---|---:|---|
| `--bodies N` | `100000` | Number of generated bodies (plus the central body). |
| `--steps S` | `100` | Total number of simulation steps. |
| `--warmup W` | `5` | Initial steps excluded from measurement (`0 <= W < S`). |
| `--seed K` | `1000` | Seed for body generation. |
| `--run-id R` | `0` | Run label (printed in output only). |
| `--distribution D` | `cusp` | Test distribution: `cusp`, `uniform`, or `disk`. |
| `--spaceSize M` | `ACCURATE` | `SMALL` (2^20), `MEDIUM` (2^30), `BIG` (2^40), or `ACCURATE` (dynamic bounding box). The creation radius is `spaceSize/4`; in `ACCURATE` mode the creation radius is `1024.0`. |
| `--quiet` | off | Suppress the summary on `stderr`. |
| `--help` |  | Show CLI help. |

Notes:
- `theta` is not a CLI parameter; the selected spatial structure chooses it based on `N`.
- The test distribution is generated before measurement. Initial Morton ordering and the initial tree/force computation also happen before the measured loop.
- Warm-up steps are executed but excluded from the reported mean.

## Output

- **`stdout`** (machine-readable, always): CSV-like lines
  - `META,runId,structure,nInitial,steps,warmup,seed,theta,CAPACITY,nFinal,deleted,distribution`
  - `STEP,runId,structure,step,total_us,create_us,insert_us,mass_us,forces_us,kick_us,drift_us,collisions_us,delete_us,bbox_us,unaccounted_us,n`
  - `MEAN,runId,structure,total_us,create_us,insert_us,mass_us,forces_us,kick_us,drift_us,collisions_us,delete_us,bbox_us,unaccounted_us` (mean over measured steps only)
- **`stderr`** (summary, unless `--quiet`): structure name, initial/final body count (deleted), theta (and whether it changed), `CAPACITY`, measured/warm-up steps, and mean per phase in microseconds (`total/delete/bbox/create/insert/mass/forces/kick/drift/collisions/unaccounted`).

Example:

```bash
./build/GravitySim --bodies 100000 --steps 100 --warmup 5 --distribution cusp --spaceSize ACCURATE --seed 1000
```

## Architecture
This project follows a modular monolith architecture.

## Notes
All aspects of this project are subject to change as I learn more about software development and numerical simulations.
Some implementations may be experimental, suboptimal, or refactored later as the project evolves, including parts of the architecture.
