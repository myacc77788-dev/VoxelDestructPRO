using System;
using VoxelDestruct.Math;

namespace VoxelDestruct.Physics3D
{
    public abstract class Shape3D
    {
        public abstract Aabb3 Bounds(Vec3 position,Quat rotation);
        internal abstract Vec3 InverseInertia(float mass);
    }
    public sealed class SphereShape : Shape3D
    {
        public float Radius { get; }
        public SphereShape(float radius){if(radius<=0)throw new ArgumentOutOfRangeException(nameof(radius));Radius=radius;}
        public override Aabb3 Bounds(Vec3 p,Quat rotation){var r=Vec3.One*Radius;return new Aabb3(p-r,p+r);}
        internal override Vec3 InverseInertia(float mass){var inertia=.4f*mass*Radius*Radius;return inertia>0?Vec3.One/inertia:Vec3.Zero;}
    }
    /// <summary>Oriented 3D box collider using SAT in narrow phase.</summary>
    public sealed class BoxShape3D : Shape3D
    {
        public Vec3 HalfExtents { get; }
        public BoxShape3D(Vec3 halfExtents){if(halfExtents.X<=0||halfExtents.Y<=0||halfExtents.Z<=0)throw new ArgumentOutOfRangeException(nameof(halfExtents));HalfExtents=halfExtents;}
        public override Aabb3 Bounds(Vec3 p,Quat rotation)
        {
            var x=Vec3.Abs(rotation.Rotate(new Vec3(1,0,0)));var y=Vec3.Abs(rotation.Rotate(new Vec3(0,1,0)));var z=Vec3.Abs(rotation.Rotate(new Vec3(0,0,1)));
            var extent=x*HalfExtents.X+y*HalfExtents.Y+z*HalfExtents.Z;return new Aabb3(p-extent,p+extent);
        }
        internal override Vec3 InverseInertia(float mass)
        {
            if(mass<=0)return Vec3.Zero;var ix=mass*(HalfExtents.Y*HalfExtents.Y+HalfExtents.Z*HalfExtents.Z)/3f;var iy=mass*(HalfExtents.X*HalfExtents.X+HalfExtents.Z*HalfExtents.Z)/3f;var iz=mass*(HalfExtents.X*HalfExtents.X+HalfExtents.Y*HalfExtents.Y)/3f;return new Vec3(1/ix,1/iy,1/iz);
        }
    }
    public readonly struct Aabb3
    {
        public readonly Vec3 Min,Max;
        public Aabb3(Vec3 min,Vec3 max){Min=min;Max=max;}
        public bool Overlaps(Aabb3 b)=>Min.X<=b.Max.X&&Max.X>=b.Min.X&&Min.Y<=b.Max.Y&&Max.Y>=b.Min.Y&&Min.Z<=b.Max.Z&&Max.Z>=b.Min.Z;
    }
}
