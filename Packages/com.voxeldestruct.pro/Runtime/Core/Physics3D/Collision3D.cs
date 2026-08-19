using System;
using VoxelDestruct.Math;

namespace VoxelDestruct.Physics3D
{
    internal static class Collision3D
    {
        public static bool TryContact(RigidBody3D a,RigidBody3D b,out Contact3D c)
        {
            if(!a.Shape.Bounds(a.Position).Overlaps(b.Shape.Bounds(b.Position))){c=default;return false;}
            if(a.Shape is SphereShape sa&&b.Shape is SphereShape sb)return Spheres(a,b,sa,sb,out c);
            if(a.Shape is BoxShape3D ba&&b.Shape is BoxShape3D bb)return Boxes(a,b,ba,bb,out c);
            if(a.Shape is SphereShape sphere&&b.Shape is BoxShape3D box)return SphereBox(a,b,sphere,box,out c);
            if(a.Shape is BoxShape3D boxA&&b.Shape is SphereShape sphereB){if(!SphereBox(b,a,sphereB,boxA,out var r)){c=default;return false;}c=new Contact3D(a,b,-r.Normal,r.Point,r.Penetration);return true;}
            c=default;return false;
        }
        private static bool Spheres(RigidBody3D a,RigidBody3D b,SphereShape sa,SphereShape sb,out Contact3D c)
        {var d=b.Position-a.Position;var sum=sa.Radius+sb.Radius;var ds=d.LengthSquared;if(ds>sum*sum){c=default;return false;}var l=MathF.Sqrt(ds);var n=l>1e-6f?d/l:new Vec3(1,0,0);c=new Contact3D(a,b,n,a.Position+n*sa.Radius,sum-l);return true;}
        private static bool Boxes(RigidBody3D a,RigidBody3D b,BoxShape3D sa,BoxShape3D sb,out Contact3D c)
        {
            var d=b.Position-a.Position;var o=new Vec3(sa.HalfExtents.X+sb.HalfExtents.X-MathF.Abs(d.X),sa.HalfExtents.Y+sb.HalfExtents.Y-MathF.Abs(d.Y),sa.HalfExtents.Z+sb.HalfExtents.Z-MathF.Abs(d.Z));
            if(o.X<0||o.Y<0||o.Z<0){c=default;return false;} Vec3 n;float p;
            if(o.X<=o.Y&&o.X<=o.Z){n=new Vec3(d.X<0?-1:1,0,0);p=o.X;}else if(o.Y<=o.Z){n=new Vec3(0,d.Y<0?-1:1,0);p=o.Y;}else{n=new Vec3(0,0,d.Z<0?-1:1);p=o.Z;}
            c=new Contact3D(a,b,n,(a.Position+b.Position)*.5f,p);return true;
        }
        private static bool SphereBox(RigidBody3D a,RigidBody3D b,SphereShape s,BoxShape3D box,out Contact3D c)
        {
            var l=a.Position-b.Position;var q=new Vec3(Clamp(l.X,-box.HalfExtents.X,box.HalfExtents.X),Clamp(l.Y,-box.HalfExtents.Y,box.HalfExtents.Y),Clamp(l.Z,-box.HalfExtents.Z,box.HalfExtents.Z));var point=b.Position+q;var d=point-a.Position;var ds=d.LengthSquared;
            if(ds>s.Radius*s.Radius){c=default;return false;}Vec3 n;float p;
            if(ds>1e-8f){var len=MathF.Sqrt(ds);n=d/len;p=s.Radius-len;}else{var gap=new Vec3(box.HalfExtents.X-MathF.Abs(l.X),box.HalfExtents.Y-MathF.Abs(l.Y),box.HalfExtents.Z-MathF.Abs(l.Z));if(gap.X<=gap.Y&&gap.X<=gap.Z){n=new Vec3(l.X>0?-1:1,0,0);p=s.Radius+gap.X;}else if(gap.Y<=gap.Z){n=new Vec3(0,l.Y>0?-1:1,0);p=s.Radius+gap.Y;}else{n=new Vec3(0,0,l.Z>0?-1:1);p=s.Radius+gap.Z;}}
            c=new Contact3D(a,b,n,point,p);return true;
        }
        private static float Clamp(float x,float a,float b)=>MathF.Max(a,MathF.Min(b,x));
    }
}
