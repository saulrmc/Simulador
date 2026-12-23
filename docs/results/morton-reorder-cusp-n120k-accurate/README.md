# Morton Reorder Benchmark

Comparison of the two Morton reorder strategies evaluated for the shared Morton spatial-locality decision.

## Project State

- `feat/morton-metadata-sort`: `eb6c910`
- `feat/morton-physical-sort`: `0b1a64d`

These are the branch commits whose builds produced the traces in this folder.

## Configuration

- Case: `cusp` distribution, `ACCURATE` space size (dynamic bounding box).
- Initial bodies: 120001.
- Measured steps per run: 60 (`warmup`: 10 discarded steps before measurement).
- Runs: 10 per branch (seeds 1000-1009).
- Structures measured in each run: `Octree` and `LinearOctree` (both build variants, `USE_LINEAR_OCTREE=OFF/ON`).
- Branches compared:
  - `morton-metadata-sort` (`feat/morton-metadata-sort`): refresh Morton codes and reorder lightweight body-index metadata during rebuild; physical SoA layout unchanged during the step.
  - `morton-physical-sort` (`feat/morton-physical-sort`): refresh Morton codes and physically reorder the `CelestialBodies` SoA during rebuild.
- Spatial-structure parameters recorded in traces: `theta=0.7`, `CAPACITY=4`.
- Notes: final body count / deleted bodies vary by run (see `META` lines in each trace).

## Measurement Protocol

- Both structures were executed per run with the same seed and the same workload.
- The execution order of the two structures was alternated between runs to reduce thermal/run-order bias.
- Each execution was pinned to a single CPU core.
- Warmup steps were excluded from the measured `STEP`/`MEAN` rows.
- Times are reported in microseconds (`us`) in CSV traces (`META`, `STEP`, `MEAN` rows).

## Hardware

- CPU: Intel(R) Core(TM) i3-10100T CPU @ 3.00GHz (1 socket, 4 cores, 8 threads; max 3.80 GHz, min 0.80 GHz).
- RAM: 11 GiB.
- OS: Arch Linux (kernel `Linux 7.3.7-arch1-1 x86_64 GNU/Linux`).
- CPU frequency governor during capture: `powersave`.

## Artifacts

- `morton-metadata-sort/trace.csv`
- `morton-physical-sort/trace.csv`

## Trace Format (`trace.csv`)

Each CSV file has no header row. The first column is the record type (`META`, `STEP`, or `MEAN`). Times are in microseconds (`us`).

### `META` row (one per run/structure)

`META,runId,structure,nInitial,steps,warmup,seed,thetaFinal,capacity,nFinal,deleted,distribution`

| Column | Meaning |
|---|---|
| `runId` | Run index (0-based). |
| `structure` | Spatial structure used: `Octree` or `LinearOctree`. |
| `nInitial` | Number of bodies before the measured run. |
| `steps` | Total simulation steps executed. |
| `warmup` | Initial steps discarded from measurement. |
| `seed` | Random seed for body generation. |
| `thetaFinal` | Final theta value recorded by the structure. |
| `capacity` | Node capacity (`CAPACITY`). |
| `nFinal` | Number of bodies after the run. |
| `deleted` | Bodies removed during the run (`nInitial - nFinal`). |
| `distribution` | Body distribution (`cusp`, `uniform`, or `disk`). |

### `STEP` row (one per measured step)

`STEP,runId,structure,stepIndex,total_us,create_us,insert_us,mass_us,forces_us,kick_us,drift_us,coll_us,del_us,bbox_us,unaccounted_us,nBodies`

| Column | Meaning |
|---|---|
| `runId` | Run index. |
| `structure` | Spatial structure used. |
| `stepIndex` | Step index (`warmup..steps-1`; warmup steps are not emitted). |
| `total_us` | Wall time of the full step. |
| `create_us` | Spatial-structure creation/allocation time. |
| `insert_us` | Body insertion/rebuild insertion phase time. |
| `mass_us` | Node mass/center-of-mass refresh time. |
| `forces_us` | Force/acceleration calculation time. |
| `kick_us` | Leapfrog kick phase time (both kicks). |
| `drift_us` | Leapfrog drift phase time. |
| `coll_us` | Collision handling time. |
| `del_us` | Previous-tree destruction time. |
| `bbox_us` | Bounding-box/root-space computation time. |
| `unaccounted_us` | `total_us - (create_us + insert_us + mass_us + forces_us + kick_us + drift_us + coll_us + del_us + bbox_us)`. |
| `nBodies` | Body count at the end of the step. |

### `MEAN` row (one per run/structure)

`MEAN,runId,structure,total_us,create_us,insert_us,mass_us,forces_us,kick_us,drift_us,coll_us,del_us,bbox_us,unaccounted_us`

Contains the arithmetic mean of the measured `STEP` rows (post-warmup) for the same run/structure. Columns have the same meaning as in `STEP`, except `stepIndex` and `nBodies` are not included.
