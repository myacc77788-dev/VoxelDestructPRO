using System;
using VoxelDestruct.Math;

namespace VoxelDestruct.Physics3D
{
    internal static class Collision3D
    {
        public static bool TryContact(RigidBody3D a,RigidBody3D b,out Contact3D c)
        {
            if(!a.Shape.Bounds(a.Position,a.Rotation).Overlaps(b.Shape.Bounds(b.Position,b.Rotation))){c=default;return false;}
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
            var axesA=Axes(a.Rotation);var axesB=Axes(b.Rotation);var centerDelta=b.Position-a.Position;var bestNormal=Vec3.Zero;var minimum=float.MaxValue;
            for(var i=0;i<3;i++)if(!TestAxis(axesA[i],centerDelta,axesA,sa.HalfExtents,axesB,sb.HalfExtents,ref minimum,ref bestNormal)){c=default;return false;}
            for(var i=0;i<3;i++)if(!TestAxis(axesB[i],centerDelta,axesA,sa.HalfExtents,axesB,sb.HalfExtents,ref minimum,ref bestNormal)){c=default;return false;}
            for(var i=0;i<3;i++)for(var j=0;j<3;j++){var axis=Vec3.Cross(axesA[i],axesB[j]);if(axis.LengthSquared>1e-10f&&!TestAxis(axis.Normalized,centerDelta,axesA,sa.HalfExtents,axesB,sb.HalfExtents,ref minimum,ref bestNormal)){c=default;return false;}}
            var point=(Support(a.Position,axesA,sa.HalfExtents,bestNormal)+Support(b.Position,axesB,sb.HalfExtents,-bestNormal))*.5f;c=new Contact3D(a,b,bestNormal,point,minimum);return true;
        }
        private static bool TestAxis(Vec3 axis,Vec3 delta,Vec3[] axesA,Vec3 halfA,Vec3[] axesB,Vec3 halfB,ref float minimum,ref Vec3 bestNormal)
        {
            var ra=Radius(axis,axesA,halfA);var rb=Radius(axis,axesB,halfB);var distance=MathF.Abs(Vec3.Dot(delta,axis));var overlap=ra+rb-distance;if(overlap<0)return false;if(overlap<minimum){minimum=overlap;bestNormal=Vec3.Dot(delta,axis)<0?-axis:axis;}return true;
        }
        private static float Radius(Vec3 axis,Vec3[] boxAxes,Vec3 half)=>MathF.Abs(Vec3.Dot(axis,boxAxes[0]))*half.X+MathF.Abs(Vec3.Dot(axis,boxAxes[1]))*half.Y+MathF.Abs(Vec3.Dot(axis,boxAxes[2]))*half.Z;
        private static Vec3 Support(Vec3 center,Vec3[] axes,Vec3 half,Vec3 direction)=>center+axes[0]*(Vec3.Dot(axes[0],direction)>=0?half.X:-half.X)+axes[1]*(Vec3.Dot(axes[1],direction)>=0?half.Y:-half.Y)+axes[2]*(Vec3.Dot(axes[2],direction)>=0?half.Z:-half.Z);
        private static Vec3[] Axes(Quat rotation)=>new[]{rotation.Rotate(new Vec3(1,0,0)),rotation.Rotate(new Vec3(0,1,0)),rotation.Rotate(new Vec3(0,0,1))};
        private static bool SphereBox(RigidBody3D sphereBody,RigidBody3D boxBody,SphereShape sphere,BoxShape3D box,out Contact3D c)
        {
            var local=boxBody.Rotation.InverseRotate(sphereBody.Position-boxBody.Position);var q=new Vec3(Clamp(local.X,-box.HalfExtents.X,box.HalfExtents.X),Clamp(local.Y,-box.HalfExtents.Y,box.HalfExtents.Y),Clamp(local.Z,-box.HalfExtents.Z,box.HalfExtents.Z));var localDelta=q-local;var ds=localDelta.LengthSquared;
            if(ds>sphere.Radius*sphere.Radius){c=default;return false;}Vec3 localNormal;float penetration;
            if(ds>1e-8f){var length=MathF.Sqrt(ds);localNormal=localDelta/length;penetration=sphere.Radius-length;}
            else{var gap=new Vec3(box.HalfExtents.X-MathF.Abs(local.X),box.HalfExtents.Y-MathF.Abs(local.Y),box.HalfExtents.Z-MathF.Abs(local.Z));if(gap.X<=gap.Y&&gap.X<=gap.Z){localNormal=new Vec3(local.X>0?-1:1,0,0);penetration=sphere.Radius+gap.X;q=new Vec3(local.X>0?box.HalfExtents.X:-box.HalfExtents.X,local.Y,local.Z);}else if(gap.Y<=gap.Z){localNormal=new Vec3(0,local.Y>0?-1:1,0);penetration=sphere.Radius+gap.Y;q=new Vec3(local.X,local.Y>0?box.HalfExtents.Y:-box.HalfExtents.Y,local.Z);}else{localNormal=new Vec3(0,0,local.Z>0?-1:1);penetration=sphere.Radius+gap.Z;q=new Vec3(local.X,local.Y,local.Z>0?box.HalfExtents.Z:-box.HalfExtents.Z);}}
            var normal=boxBody.Rotation.Rotate(localNormal);var point=boxBody.Position+boxBody.Rotation.Rotate(q);c=new Contact3D(sphereBody,boxBody,normal,point,penetration);return true;
        }
        private static float Clamp(float x,float a,float b)=>MathF.Max(a,MathF.Min(b,x));
    }
}
