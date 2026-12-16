# ADR-002 – Vec3 as a Local Value Object During the SoA Migration

## Context

`CelestialBodies` previously stored position, velocity, and force as `std::vector<Vec3>` (array of structures). This layout interleaves `x`, `y`, and `z` per body and makes it easy to construct `Vec3` temporaries in calculation paths.

The simulator has performance-sensitive paths (force calculation, integration, Morton coding/querying, collision handling, and bounding-box computation) where component-wise access and a structure-of-arrays (SoA) layout (`posXs/Ys/Zs`, `velXs/Ys/Zs`, `forceXs/Ys/Zs`) are a better fit. A SoA layout improves data locality for component access and avoids unnecessary per-body/per-step object construction. Some code paths were already consuming scalar components directly.

During the migration, it was necessary to decide whether to remove `Vec3` entirely or keep it for specific uses.

## Decision

- Use scalar SoA storage as the canonical representation for body data in `CelestialBodies`; `Vec3` instances are not stored.
- Keep `Vec3` (`src/Commons/Vec3.h`) as a local value object/wrapper for parameters, return values, and temporary values in contexts that are not performance-sensitive.
- Provide `Vec3`-based adapters in `CelestialBodies` that convert to and from the scalar arrays on the fly for compatibility during the migration. No persistent duplicate representation is kept.
- Use scalar components / scalar API overloads in hot paths (force calculation, integration, collision handling, Morton coding/querying, and bounding-box computation), and avoid constructing `Vec3` objects per body per step.
- Preserve operation atomicity for position, velocity, and force updates: prefer atomic overloads (`x, y, z` or `Vec3`) and indexed component setters, and avoid split insertion APIs that update one component at a time for the same entity.

## Rationale

The main reason for moving away from `Vec3` in most cases is the storage and access pattern required by the simulation hot paths. Storing body data as SoA scalars makes component access explicit and avoids array-of-structures overhead in the data model.

The main reason for keeping `Vec3` is that, in the remaining role, its cost is low. `Vec3` is a 24-byte value type (three `double` values) with no heap allocation and no internal indirection. Its inline operations are equivalent to manual scalar arithmetic and are normally optimized to registers or stack values in Release builds.

In creation, configuration, and scenario-generation code (non-hot paths), passing a `Vec3` or three `double` values has no relevant memory impact. Keeping `Vec3` in these contexts preserves readability, keeps position/velocity/force updates atomic, and supports gradual migration without breaking existing callers.

## Consequences

### Positive Consequences

- Body storage is better suited for component-wise access in hot paths.
- The data model avoids persistent duplicate representations.
- Existing callers can be migrated incrementally while validating both spatial-structure variants (`Octree` and `LinearOctree`).
- Creation and setup code remains readable and keeps atomic vector updates.

### Negative Consequences

- `Vec3` has a narrower role and may appear unnecessary in the long term.
- Discipline is required to avoid using `Vec3` adapters in hot paths or reintroducing array-of-structures storage.
- Scalar APIs and `Vec3` adapters will coexist temporarily until the migration is complete.
