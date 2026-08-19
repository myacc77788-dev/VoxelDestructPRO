using System;
using VoxelDestruct.Math;

namespace VoxelDestruct.Physics3D
{
    public abstract class Shape3D { public abstract Aabb3 Bounds(Vec3 position); }
    public sealed class SphereShape : Shape3D
    {
        public float Radius { get; }
        public SphereShape(float radius){if(radius<=0)throw new ArgumentOutOfRangeException(nameof(radius));Radius=radius;}
        public override Aabb3 Bounds(Vec3 p){var r=Vec3.One*Radius;return new Aabb3(p-r,p+r);}
    }
    /// <summary>Axis-aligned 3D box collider.</summary>
    public sealed class BoxShape3D : Shape3D
    {
        public Vec3 HalfExtents { get; }
        public BoxShape3D(Vec3 halfExtents){if(halfExtents.X<=0||halfExtents.Y<=0||halfExtents.Z<=0)throw new ArgumentOutOfRangeException(nameof(halfExtents));HalfExtents=halfExtents;}
        public override Aabb3 Bounds(Vec3 p)=>new Aabb3(p-HalfExtents,p+HalfExtents);
    }
    public readonly struct Aabb3
    {
        public readonly Vec3 Min,Max;
        public Aabb3(Vec3 min,Vec3 max){Min=min;Max=max;}
        public bool Overlaps(Aabb3 b)=>Min.X<=b.Max.X&&Max.X>=b.Min.X&&Min.Y<=b.Max.Y&&Max.Y>=b.Min.Y&&Min.Z<=b.Max.Z&&Max.Z>=b.Min.Z;
    }
}
