# Destruction Demo setup

1. Create a cube-like empty GameObject and add `VoxelDestructBody`.
2. Assign a material to its MeshRenderer (and optionally Fragment Material).
3. Add `VoxelRaycastDamage` to the camera.
4. Enter Play Mode and click the generated voxel object.

Bottom-layer voxels are anchors by default. Damage removes cells; disconnected islands are converted to convex Unity Rigidbody fragments.
