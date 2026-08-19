using System;

namespace VoxelDestruct.Math
{
    public readonly struct Int3 : IEquatable<Int3>
    {
        public readonly int X; public readonly int Y; public readonly int Z;
        public Int3(int x, int y, int z) { X=x; Y=y; Z=z; }
        public static Int3 operator +(Int3 a, Int3 b) => new Int3(a.X+b.X,a.Y+b.Y,a.Z+b.Z);
        public bool Equals(Int3 o) => X==o.X && Y==o.Y && Z==o.Z;
        public override bool Equals(object? obj) => obj is Int3 p && Equals(p);
        public override int GetHashCode() { unchecked { return ((X * 397) ^ Y) * 397 ^ Z; } }
        public override string ToString() => $"({X}, {Y}, {Z})";
    }
}
