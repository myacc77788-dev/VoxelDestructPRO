using System.Collections.Generic;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics2D
{
    /// <summary>Deterministic sweep-and-prune broad phase on the X axis.</summary>
    internal static class SweepBroadPhase2D
    {
        internal readonly struct Pair
        {
            public readonly RigidBody2D A, B;
            public Pair(RigidBody2D a, RigidBody2D b) { A=a; B=b; }
        }
        private readonly struct Proxy
        {
            public readonly RigidBody2D Body; public readonly Aabb2 Bounds;
            public Proxy(RigidBody2D body) { Body=body; Bounds=body.Shape.Bounds(body.Position); }
        }
        public static List<Pair> Build(IReadOnlyList<RigidBody2D> bodies)
        {
            var proxies=new List<Proxy>(bodies.Count);
            foreach(var body in bodies) proxies.Add(new Proxy(body));
            proxies.Sort((a,b)=>{var x=a.Bounds.Min.X.CompareTo(b.Bounds.Min.X);return x!=0?x:a.Body.Id.CompareTo(b.Body.Id);});
            var result=new List<Pair>();
            for(var i=0;i<proxies.Count;i++) for(var j=i+1;j<proxies.Count&&proxies[j].Bounds.Min.X<=proxies[i].Bounds.Max.X;j++)
            {
                var a=proxies[i];var b=proxies[j];
                if(a.Body.Type==BodyType.Static&&b.Body.Type==BodyType.Static)continue;
                if((a.Body.CollisionMask&b.Body.CollisionLayer)==0||(b.Body.CollisionMask&a.Body.CollisionLayer)==0)continue;
                if(a.Bounds.Overlaps(b.Bounds))result.Add(a.Body.Id<b.Body.Id?new Pair(a.Body,b.Body):new Pair(b.Body,a.Body));
            }
            result.Sort((a,b)=>{var first=a.A.Id.CompareTo(b.A.Id);return first!=0?first:a.B.Id.CompareTo(b.B.Id);});
            return result;
        }
    }
}
