# PhysX parity plan

PhysX represents decades of engineering across CPU architectures and console SDKs. VoxelDestructPRO does not claim drop-in parity. The project advances in testable layers:

1. **Foundation (implemented):** fixed stepping, impulse contacts, sleeping, filtering, triggers, queries, deterministic sweep-and-prune.
2. **Rigid-body fidelity (implemented):** quaternion orientation, world-space inertia, angular impulses, OBB SAT, sphere/OBB contacts.
3. **Constraints:** distance/hinge/fixed joints, warm starting, manifolds and solver islands.
4. **Robust collision:** capsules, convex hulls, GJK/EPA, persistent manifolds and dynamic AABB tree.
5. **High-speed simulation:** speculative contacts, swept CCD and sub-stepping policies.
6. **Scale and tooling:** multithreaded islands, SIMD/Burst paths, profiler counters, serialization and visual debugger.
7. **Production validation:** fuzzing, long-running stability suites and platform-specific determinism envelopes.

Each layer must ship with tests and benchmarks before the next one is described as production-ready.
