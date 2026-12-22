# Morton Reorder Strategy Evaluation

## Status

Proposed

## Context

After adopting Morton codes as a shared spatial-locality mechanism, the simulator still needs to decide how Morton order is applied during rebuilds. Body positions change during the simulation, so Morton codes derived from those positions must be refreshed before the spatial structure is rebuilt.

Two implementation strategies are possible. One keeps the physical `CelestialBodies` SoA layout stable during the step and reorders only lightweight metadata. The other physically reorders the SoA during rebuild so structure ranges map directly to contiguous body storage.

Because both strategies have plausible but different performance trade-offs, the project needs a controlled comparison before selecting one.

## Decision

- Evaluate two Morton reorder strategies in separate branches created from the same baseline.
- Keep the comparison controlled by using the same benchmark entry point (`bench/run_bench.sh`), the same workload parameters and seeds, and both build variants (`USE_LINEAR_OCTREE=OFF` and `USE_LINEAR_OCTREE=ON`).
- Compare the following strategies:
  - `feat/morton-metadata-sort`: refresh Morton codes and reorder lightweight body-index metadata during rebuild; keep the physical SoA layout unchanged during the step.
  - `feat/morton-physical-sort`: refresh Morton codes and physically reorder the `CelestialBodies` SoA during rebuild so spatial-structure ranges refer to contiguous body data directly.
- Select the strategy that provides the better measured total-step result without functional regressions. The selection should also consider the phase breakdown (`insert`, `mass`, `forces`, `total`, and `unaccounted`) to understand where the cost moves.
- Record the selected branch and benchmark outcome when this decision is closed.

## Rationale

This comparison isolates a performance-sensitive layout decision while keeping the Morton key, spatial-structure semantics, benchmark format, and build variants fixed. It avoids committing to a memory-layout strategy based on intuition alone.

The metadata strategy minimizes data movement but may leave body-data access indirect. The physical reorder strategy increases data movement but may improve locality and make contiguous loads simpler for future SIMD work.

## Consequences

### Positive Consequences

- The final reorder strategy is based on measured simulator behavior.
- Both spatial structures are evaluated under the same Morton-order contract.
- The performance trade-off between data movement and data locality is made explicit.

### Negative Consequences

- The project temporarily carries two implementation branches for the same pending decision.
- Benchmark results can be sensitive to workload distribution, body count, and space mode, so the comparison must cover representative cases.
- Until the comparison is closed, documentation and implementation details related to per-rebuild ordering remain provisional.

## Alternatives Considered

- Choose physical SoA reordering without measurement: rejected. It improves contiguity but adds memory movement across all SoA columns.
- Choose metadata-only reordering without measurement: rejected. It avoids SoA movement but may preserve indirect access patterns in hot loops.
- Reorder the SoA on every position update outside rebuild boundaries: rejected for now because it would add synchronization and movement cost without a clear measured benefit.
