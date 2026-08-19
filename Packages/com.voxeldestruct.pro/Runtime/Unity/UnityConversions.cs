using UnityEngine;
using VoxelDestruct.Math;

namespace VoxelDestruct.Unity
{
    internal static class UnityConversions
    {
        public static Vec3 ToCore(this Vector3 value)=>new Vec3(value.x,value.y,value.z);
        public static Vector3 ToUnity(this Vec3 value)=>new Vector3(value.X,value.Y,value.Z);
    }
}
