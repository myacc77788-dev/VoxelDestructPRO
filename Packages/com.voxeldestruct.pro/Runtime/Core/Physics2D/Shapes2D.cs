using System;
using VoxelDestruct.Math;

namespace VoxelDestruct.Physics2D
{
    public abstract class Shape2D
    {
        public abstract Aabb2 Bounds(Vec2 position);
        public abstract float Inertia(float mass);
    }

    public sealed class CircleShape : Shape2D
    {
        public float Radius { get; }
        public CircleShape(float radius) { if (radius <= 0) throw new ArgumentOutOfRangeException(nameof(radius)); Radius = radius; }
        public override Aabb2 Bounds(Vec2 p) { var r = new Vec2(Radius, Radius); return new Aabb2(p-r,p+r); }
        public override float Inertia(float mass) => 0.5f * mass * Radius * Radius;
    }

    /// <summary>Axis-aligned box. Rotation is visual/dynamic state; collision bounds remain axis-aligned.</summary>
    public sealed class BoxShape : Shape2D
    {
        public Vec2 HalfExtents { get; }
        public BoxShape(Vec2 halfExtents)
        {
            if (halfExtents.X <= 0 || halfExtents.Y <= 0) throw new ArgumentOutOfRangeException(nameof(halfExtents));
            HalfExtents = halfExtents;
        }
        public override Aabb2 Bounds(Vec2 p) => new Aabb2(p-HalfExtents,p+HalfExtents);
        public override float Inertia(float mass) => mass * (HalfExtents.X*HalfExtents.X + HalfExtents.Y*HalfExtents.Y) / 3f;
    }

    public readonly struct Aabb2
    {
        public readonly Vec2 Min, Max;
        public Aabb2(Vec2 min, Vec2 max) { Min=min; Max=max; }
        public bool Overlaps(Aabb2 b) => Min.X <= b.Max.X && Max.X >= b.Min.X && Min.Y <= b.Max.Y && Max.Y >= b.Min.Y;
    }
}
