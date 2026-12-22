# Morton Reorder Strategy Evaluation

## Status

Accepted

## Context

After adopting Morton codes as a shared spatial-locality mechanism, the simulator still needs to decide how Morton order is applied during rebuilds. Body positions change during the simulation, so Morton codes derived from those positions must be refreshed before the spatial structure is rebuilt.

Two implementation strategies are possible. One keeps the physical `CelestialBodies` SoA layout stable during the step and reorders only lightweight metadata. The other physically reorders the SoA during rebuild so structure ranges map directly to contiguous body storage.

Because both strategies have plausible but different performance trade-offs, the project compared both before selecting one.

## Decision

- Evaluate two Morton reorder strategies in separate branches created from the same baseline.
- Keep the comparison controlled by using the same benchmark entry point, the same workload parameters and seeds, and both build variants (`USE_LINEAR_OCTREE=OFF` and `USE_LINEAR_OCTREE=ON`).
- Compare the following strategies:
  - `feat/morton-metadata-sort`: refresh Morton codes and reorder lightweight body-index metadata during rebuild; keep the physical SoA layout unchanged during the step.
  - `feat/morton-physical-sort`: refresh Morton codes and physically reorder the `CelestialBodies` SoA during rebuild so spatial-structure ranges refer to contiguous body data directly.
- Select `feat/morton-physical-sort` as the reorder strategy.

## Rationale

The benchmark comparison did not show a relevant difference in total execution time between the two branches for either `Octree` or `LinearOctree`. The result was effectively a tie.

This outcome supports selecting physical SoA reordering. Physical reordering introduces an explicit computational and memory-movement cost during rebuild, but the total execution time did not increase. This indicates that the remaining phases benefited from the in-memory ordering of the SoA (contiguous body ranges and direct access to sorted body data). If that locality benefit had not existed, the additional reorder cost would have increased total execution time, or the phase-level differences between the two branches would have been negligible.

The metadata-sort branch is not deleted, even for now, because the measured total result was practically tied. It remains available as a reference implementation until there is further evidence that justifies removing it.

## Consequences

### Positive Consequences

- The selected strategy is based on measured simulator behavior rather than intuition alone.
- Spatial structures operate over physically Morton-ordered SoA ranges, with contiguous and direct access to body data.
- The reorder cost is justified by the observed locality benefit in the remaining phases, given that total execution time remained effectively unchanged.
- The implementation keeps a shared reorder path in `CalculationManager` and simplifies structure-side access by avoiding indirect body-index mapping.

### Negative Consequences

- Each rebuild pays the cost of physically reordering SoA columns.
- The benchmark evidence is a practical tie in total time, not a strong total-time win; the decision relies on phase trade-offs and implementation/locality benefits.
- `feat/morton-metadata-sort` remains as an unmerged reference branch until further notice, so the alternative implementation still exists outside `master`.
