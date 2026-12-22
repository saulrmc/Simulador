# Morton Codes for Shared Spatial Locality

## Context

The simulator evaluates two spatial structures (`Octree` and `LinearOctree`) over the same `CelestialBodies` structure-of-arrays (SoA) storage. Both structures are rebuilt during the simulation step, and force calculation and tree traversal benefit when bodies that are close in space are also close in memory.

Before this change, body ordering was not defined as a shared spatial-layout contract between the two structures. Morton (Z-order) encoding maps 3D positions to a 1D key that preserves spatial locality and can be used as a sort key. Normalizing positions into Morton codes requires a known spatial domain.

## Decision

- Use Morton codes as the shared spatial-locality mechanism for both `Octree` and `LinearOctree`.
- Store Morton codes as a derived `uint64_t` SoA column in `CelestialBodies`, and keep this column consistent during swap, copy, pop, and deletion operations.
- Keep Morton logic in `src/Physics/space_filling_curves/Morton.h` (resolution, encoding, code recomputation, and sort helpers) instead of placing it inside a specific spatial structure.
- Treat the Morton code as a sort key, not as a dense container index (`0..N-1`).
- Require a known simulation space before Morton normalization:
  - `--spaceSize BIG|MEDIUM|SMALL` uses a fixed power-of-two space size, with the creation region bounded by a radius of `spaceSize/4`.
  - `--spaceSize ACCURATE` preserves the previous dynamic bounding-box behavior.
- Perform an initial Morton ordering once before the first force update and before the measured simulation loop.
- On each rebuild, refresh Morton codes from current positions and rebuild structure ranges using Morton order. The choice between reordering physical SoA storage and reordering only lightweight metadata is documented separately.

## Rationale

A shared Morton policy avoids duplicating spatial-order logic across structures and keeps `Octree` and `LinearOctree` comparable. Sorting by Morton code groups nearby bodies, which improves traversal locality and makes contiguous structure ranges natural.

Fixed space modes provide a stable normalization domain for Morton codes, while `ACCURATE` preserves the previous adaptive bounding-box mode. The initial ordering cost is accepted outside measurement because it establishes a consistent starting layout without affecting the measured step loop.

## Consequences

### Positive Consequences

- Both structures use the same spatial-order source.
- Spatial traversal works over Morton-ordered body ranges.
- The initial layout is established once before measurement.
- Morton-related behavior is centralized in one shared component.

### Negative Consequences

- Morton normalization requires a known spatial domain.
- Fixed space modes do not resize when bodies escape the configured space. This is a known pending limitation; escaped bodies may be represented poorly by the fixed domain.
- Recomputing the simulation space on every step would be expensive because it would require recalculating bounding boxes, recomputing Morton codes, and rebuilding/updating spatial-structure attributes.
- Per-rebuild reordering has a CPU and memory-movement cost that must be justified by benchmark results.

## Alternatives Considered

- Insert bodies in Morton order at creation time: rejected. Naive insertion-order maintenance is costly and complex, and Morton codes are not dense indices.
- Recompute and resize the simulation space on every step: rejected for now because of the additional bounding-box, recoding, and rebuild cost.
