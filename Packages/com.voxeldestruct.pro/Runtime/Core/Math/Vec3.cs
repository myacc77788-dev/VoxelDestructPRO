using System;

namespace VoxelDestruct.Math
{
    public readonly struct Vec3 : IEquatable<Vec3>
    {
        public readonly float X; public readonly float Y; public readonly float Z;
        public Vec3(float x, float y, float z) { X = x; Y = y; Z = z; }
        public static Vec3 Zero => new Vec3(0, 0, 0);
        public static Vec3 One => new Vec3(1, 1, 1);
        public static Vec3 Up => new Vec3(0, 1, 0);
        public float LengthSquared => X * X + Y * Y + Z * Z;
        public float Length => MathF.Sqrt(LengthSquared);
        public Vec3 Normalized => Length > 1e-7f ? this / Length : Zero;
        public static float Dot(Vec3 a, Vec3 b) => a.X*b.X + a.Y*b.Y + a.Z*b.Z;
        public static Vec3 Cross(Vec3 a, Vec3 b) => new Vec3(a.Y*b.Z-a.Z*b.Y, a.Z*b.X-a.X*b.Z, a.X*b.Y-a.Y*b.X);
        public static Vec3 Min(Vec3 a, Vec3 b) => new Vec3(MathF.Min(a.X,b.X), MathF.Min(a.Y,b.Y), MathF.Min(a.Z,b.Z));
        public static Vec3 Max(Vec3 a, Vec3 b) => new Vec3(MathF.Max(a.X,b.X), MathF.Max(a.Y,b.Y), MathF.Max(a.Z,b.Z));
        public static Vec3 Abs(Vec3 v) => new Vec3(MathF.Abs(v.X), MathF.Abs(v.Y), MathF.Abs(v.Z));
        public static Vec3 operator +(Vec3 a, Vec3 b) => new Vec3(a.X+b.X,a.Y+b.Y,a.Z+b.Z);
        public static Vec3 operator -(Vec3 a, Vec3 b) => new Vec3(a.X-b.X,a.Y-b.Y,a.Z-b.Z);
        public static Vec3 operator -(Vec3 v) => new Vec3(-v.X,-v.Y,-v.Z);
        public static Vec3 operator *(Vec3 v,float s) => new Vec3(v.X*s,v.Y*s,v.Z*s);
        public static Vec3 operator *(float s,Vec3 v) => v*s;
        public static Vec3 Multiply(Vec3 a,Vec3 b)=>new Vec3(a.X*b.X,a.Y*b.Y,a.Z*b.Z);
        public static Vec3 operator /(Vec3 v,float s) => new Vec3(v.X/s,v.Y/s,v.Z/s);
        public bool Equals(Vec3 other) => X.Equals(other.X)&&Y.Equals(other.Y)&&Z.Equals(other.Z);
        public override bool Equals(object? obj) => obj is Vec3 v && Equals(v);
        public override int GetHashCode() => (X,Y,Z).GetHashCode();
        public override string ToString() => $"({X:0.###}, {Y:0.###}, {Z:0.###})";
    }
}
