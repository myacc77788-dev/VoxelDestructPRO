# Architecture

## Layers

- **Core/Math** — dependency-free value types shared across runtimes.
- **Core/Physics2D** — fixed-step circle/AABB rigid bodies, impulses, friction, damping and sleep.
- **Core/Physics3D** — fixed-step sphere/AABB bodies with contacts and sleep.
- **Physics broad phase** — deterministic X-axis sweep-and-prune, bilateral layer/mask filtering, triggers, overlap queries, and started/persisted/ended contact events.
- **Core/Voxels** — materials, health, radial damage, six-neighbour support graph, fragment extraction and exposed-face meshing.
- **Unity** — MonoBehaviour adapters, Unity Mesh conversion, ray/projectile damage and Rigidbody fragment creation.

The .NET project links the exact Core source shipped by the Unity Package Manager package. There is no forked implementation to drift out of sync.

## Simulation contract

Call `Update(realDelta)` when the caller has variable timing, or `Step(fixedDelta)` from an existing fixed loop. Body insertion order defines stable pair traversal. Cross-CPU bitwise determinism is not promised because the core uses IEEE `float`; deterministic replay on a single target should record commands and fixed ticks, never wall-clock deltas.

## Current collider guarantees

The initial production foundation supports circles/spheres and axis-aligned boxes. Box rotation is not included in narrow-phase bounds yet. The public shape abstraction permits adding capsules, convex hulls, SAT/GJK and a BVH without changing world consumers.

## Voxel lifecycle

1. Register one or more `VoxelMaterial` values.
2. Populate a `VoxelGrid`; mark structural cells `Anchored`.
3. Apply damage through `DestructionEngine`.
4. Anchored flood-fill identifies supported structure.
5. Remaining connected components become `VoxelFragment` values and are removed from the source grid.
6. A host decides how fragments render and simulate. The Unity adapter creates convex Rigidbody objects.

For large worlds, partition grids into chunks (recommended 16³–32³) and rebuild only dirty chunk meshes.
