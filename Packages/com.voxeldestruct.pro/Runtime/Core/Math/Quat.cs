using System;

namespace VoxelDestruct.Math
{
    /// <summary>Dependency-free unit quaternion used by the standalone 3D solver.</summary>
    public readonly struct Quat : IEquatable<Quat>
    {
        public readonly float X,Y,Z,W;
        public Quat(float x,float y,float z,float w){X=x;Y=y;Z=z;W=w;}
        public static Quat Identity=>new Quat(0,0,0,1);
        public float LengthSquared=>X*X+Y*Y+Z*Z+W*W;
        public Quat Normalized{get{var length=MathF.Sqrt(LengthSquared);return length>1e-8f?new Quat(X/length,Y/length,Z/length,W/length):Identity;}}
        public Quat Conjugate=>new Quat(-X,-Y,-Z,W);
        public static Quat AngleAxis(float radians,Vec3 axis){var normalized=axis.Normalized;var half=radians*.5f;var sine=MathF.Sin(half);return new Quat(normalized.X*sine,normalized.Y*sine,normalized.Z*sine,MathF.Cos(half));}
        public static Quat operator *(Quat a,Quat b)=>new Quat(a.W*b.X+a.X*b.W+a.Y*b.Z-a.Z*b.Y,a.W*b.Y-a.X*b.Z+a.Y*b.W+a.Z*b.X,a.W*b.Z+a.X*b.Y-a.Y*b.X+a.Z*b.W,a.W*b.W-a.X*b.X-a.Y*b.Y-a.Z*b.Z);
        public Vec3 Rotate(Vec3 value){var qv=new Vec3(X,Y,Z);var t=2f*Vec3.Cross(qv,value);return value+W*t+Vec3.Cross(qv,t);}
        public Vec3 InverseRotate(Vec3 value)=>Conjugate.Rotate(value);
        public Quat Integrate(Vec3 worldAngularVelocity,float dt){var speed=worldAngularVelocity.Length;if(speed<1e-8f)return this;return (AngleAxis(speed*dt,worldAngularVelocity/speed)*this).Normalized;}
        public bool Equals(Quat other)=>X.Equals(other.X)&&Y.Equals(other.Y)&&Z.Equals(other.Z)&&W.Equals(other.W);
        public override bool Equals(object? obj)=>obj is Quat q&&Equals(q);
        public override int GetHashCode()=>(X,Y,Z,W).GetHashCode();
        public override string ToString()=>$"({X:0.###}, {Y:0.###}, {Z:0.###}, {W:0.###})";
    }
}
