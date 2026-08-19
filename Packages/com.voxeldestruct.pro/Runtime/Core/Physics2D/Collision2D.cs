using System;
using VoxelDestruct.Math;

namespace VoxelDestruct.Physics2D
{
    internal static class Collision2D
    {
        public static bool TryContact(RigidBody2D a, RigidBody2D b, out Contact2D contact)
        {
            if (!a.Shape.Bounds(a.Position).Overlaps(b.Shape.Bounds(b.Position))) { contact=default; return false; }
            if (a.Shape is CircleShape ac && b.Shape is CircleShape bc) return CircleCircle(a,b,ac,bc,out contact);
            if (a.Shape is BoxShape ab && b.Shape is BoxShape bb) return BoxBox(a,b,ab,bb,out contact);
            if (a.Shape is CircleShape c && b.Shape is BoxShape box) return CircleBox(a,b,c,box,out contact);
            if (a.Shape is BoxShape boxA && b.Shape is CircleShape circleB)
            {
                if (!CircleBox(b,a,circleB,boxA,out var reverse)) { contact=default; return false; }
                contact=new Contact2D(a,b,-reverse.Normal,reverse.Point,reverse.Penetration); return true;
            }
            contact=default; return false;
        }

        private static bool CircleCircle(RigidBody2D a,RigidBody2D b,CircleShape sa,CircleShape sb,out Contact2D c)
        {
            var d=b.Position-a.Position; var rr=sa.Radius+sb.Radius; var ds=d.LengthSquared;
            if(ds>rr*rr){c=default;return false;}
            var len=MathF.Sqrt(ds); var n=len>1e-6f?d/len:new Vec2(1,0);
            c=new Contact2D(a,b,n,a.Position+n*sa.Radius,rr-len); return true;
        }

        private static bool BoxBox(RigidBody2D a,RigidBody2D b,BoxShape sa,BoxShape sb,out Contact2D c)
        {
            var d=b.Position-a.Position;
            var ox=sa.HalfExtents.X+sb.HalfExtents.X-MathF.Abs(d.X);
            var oy=sa.HalfExtents.Y+sb.HalfExtents.Y-MathF.Abs(d.Y);
            if(ox<0||oy<0){c=default;return false;}
            if(ox<oy) { var n=new Vec2(d.X<0?-1:1,0); c=new Contact2D(a,b,n,new Vec2(a.Position.X+n.X*sa.HalfExtents.X,(a.Position.Y+b.Position.Y)*.5f),ox); }
            else { var n=new Vec2(0,d.Y<0?-1:1); c=new Contact2D(a,b,n,new Vec2((a.Position.X+b.Position.X)*.5f,a.Position.Y+n.Y*sa.HalfExtents.Y),oy); }
            return true;
        }

        private static bool CircleBox(RigidBody2D a,RigidBody2D b,CircleShape circle,BoxShape box,out Contact2D c)
        {
            var local=a.Position-b.Position;
            var q=new Vec2(Clamp(local.X,-box.HalfExtents.X,box.HalfExtents.X),Clamp(local.Y,-box.HalfExtents.Y,box.HalfExtents.Y));
            var closest=b.Position+q; var fromCircle=closest-a.Position; var ds=fromCircle.LengthSquared;
            if(ds>circle.Radius*circle.Radius){c=default;return false;}
            Vec2 n; float penetration;
            if(ds>1e-8f){var len=MathF.Sqrt(ds);n=fromCircle/len;penetration=circle.Radius-len;}
            else
            {
                var dx=box.HalfExtents.X-MathF.Abs(local.X); var dy=box.HalfExtents.Y-MathF.Abs(local.Y);
                n=dx<dy?new Vec2(local.X>0?-1:1,0):new Vec2(0,local.Y>0?-1:1);
                penetration=circle.Radius+MathF.Min(dx,dy);
            }
            c=new Contact2D(a,b,n,closest,penetration); return true;
        }
        private static float Clamp(float v,float min,float max)=>MathF.Max(min,MathF.Min(max,v));
    }
}
