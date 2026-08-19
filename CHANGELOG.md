# Changelog

## 0.1.0 - 2026-08-19

- Added portable .NET/Unity voxel grid, damage, structural connectivity and fragment extraction.
- Added exposed-face voxel mesher and Unity runtime component.
- Added fixed-step 2D and 3D impulse simulation worlds.
- Added Unity raycast/projectile damage helpers and Rigidbody fragments.
- Added automated core tests and a GitHub Actions CI template.
- Added sweep-and-prune broad phase, collision filtering, triggers, overlap queries and true contact lifecycle events.
- Optimized radial voxel damage to scan only intersecting cells and added box damage.
- Added quaternion orientation, oriented-box SAT, sphere/OBB contacts, 3D inertia and angular impulses.
- Added body-local anchored distance joints to the 3D sequential impulse solver.
