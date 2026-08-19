using UnityEngine;
using VoxelDestruct.Math;

namespace VoxelDestruct.Unity
{
    internal static class UnityConversions
    {
        public static Vec3 ToCore(this Vector3 value)=>new Vec3(value.x,value.y,value.z);
        public static Vector3 ToUnity(this Vec3 value)=>new Vector3(value.X,value.Y,value.Z);
        public static Quat ToCore(this Quaternion value)=>new Quat(value.x,value.y,value.z,value.w);
        public static Quaternion ToUnity(this Quat value)=>new Quaternion(value.X,value.Y,value.Z,value.W);
    }
}
