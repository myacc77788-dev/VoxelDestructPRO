using System;
using System.Collections.Generic;
using VoxelDestruct.Math;

namespace VoxelDestruct.Voxels
{
    public sealed class VoxelFragment
    {
        internal VoxelFragment(List<Int3> cells,float mass,Vec3 center){Cells=cells;Mass=mass;CenterOfMass=center;}
        public IReadOnlyList<Int3> Cells{get;} public float Mass{get;} public Vec3 CenterOfMass{get;}
    }
    public sealed class DestructionResult
    {
        internal DestructionResult(List<Int3> removed,List<VoxelFragment> fragments){RemovedCells=removed;DetachedFragments=fragments;}
        public IReadOnlyList<Int3> RemovedCells{get;} public IReadOnlyList<VoxelFragment> DetachedFragments{get;}
    }
    /// <summary>Damage, connectivity and fragment extraction independent from any rendering/physics framework.</summary>
    public sealed class DestructionEngine
    {
        private static readonly Int3[] Neighbors={new Int3(1,0,0),new Int3(-1,0,0),new Int3(0,1,0),new Int3(0,-1,0),new Int3(0,0,1),new Int3(0,0,-1)};
        public DestructionEngine(VoxelGrid grid){Grid=grid??throw new ArgumentNullException(nameof(grid));}
        public VoxelGrid Grid{get;} public int MinimumFragmentSize{get;set;}=1;
        public event Action<DestructionResult>? Destroyed;

        public DestructionResult ApplyRadialDamage(Vec3 localCenter,float radius,float damage,bool extractDetached=true)
        {
            if(radius<=0)throw new ArgumentOutOfRangeException(nameof(radius));if(damage<0)throw new ArgumentOutOfRangeException(nameof(damage));
            var removed=new List<Int3>();var r2=radius*radius;
            // Restrict work to cells touched by the sphere instead of scanning the complete world.
            var minX=ClampCell((int)MathF.Floor((localCenter.X-radius)/Grid.VoxelSize),Grid.Width);var maxX=ClampCell((int)MathF.Floor((localCenter.X+radius)/Grid.VoxelSize),Grid.Width);
            var minY=ClampCell((int)MathF.Floor((localCenter.Y-radius)/Grid.VoxelSize),Grid.Height);var maxY=ClampCell((int)MathF.Floor((localCenter.Y+radius)/Grid.VoxelSize),Grid.Height);
            var minZ=ClampCell((int)MathF.Floor((localCenter.Z-radius)/Grid.VoxelSize),Grid.Depth);var maxZ=ClampCell((int)MathF.Floor((localCenter.Z+radius)/Grid.VoxelSize),Grid.Depth);
            for(var z=minZ;z<=maxZ;z++)for(var y=minY;y<=maxY;y++)for(var x=minX;x<=maxX;x++)
            {
                var p=new Int3(x,y,z);var v=Grid.Get(p);if(!v.IsSolid)continue;var d=Grid.CellCenter(p)-localCenter;var ds=d.LengthSquared;if(ds>r2)continue;
                var falloff=1-MathF.Sqrt(ds)/radius;DamageCell(p,v,damage*falloff,removed);
            }
            return Complete(removed,extractDetached);
        }

        /// <summary>Applies uniform damage to an axis-aligned region in grid-local coordinates.</summary>
        public DestructionResult ApplyBoxDamage(Vec3 localMin,Vec3 localMax,float damage,bool extractDetached=true)
        {
            if(localMax.X<localMin.X||localMax.Y<localMin.Y||localMax.Z<localMin.Z)throw new ArgumentException("Box maximum must not be below minimum.",nameof(localMax));if(damage<0)throw new ArgumentOutOfRangeException(nameof(damage));
            var removed=new List<Int3>();if(localMax.X<0||localMax.Y<0||localMax.Z<0||localMin.X>=Grid.Width*Grid.VoxelSize||localMin.Y>=Grid.Height*Grid.VoxelSize||localMin.Z>=Grid.Depth*Grid.VoxelSize)return Complete(removed,extractDetached);var minX=ClampCell((int)MathF.Floor(localMin.X/Grid.VoxelSize),Grid.Width);var maxX=ClampCell((int)MathF.Floor(localMax.X/Grid.VoxelSize),Grid.Width);var minY=ClampCell((int)MathF.Floor(localMin.Y/Grid.VoxelSize),Grid.Height);var maxY=ClampCell((int)MathF.Floor(localMax.Y/Grid.VoxelSize),Grid.Height);var minZ=ClampCell((int)MathF.Floor(localMin.Z/Grid.VoxelSize),Grid.Depth);var maxZ=ClampCell((int)MathF.Floor(localMax.Z/Grid.VoxelSize),Grid.Depth);
            for(var z=minZ;z<=maxZ;z++)for(var y=minY;y<=maxY;y++)for(var x=minX;x<=maxX;x++){var p=new Int3(x,y,z);var voxel=Grid.Get(p);if(voxel.IsSolid)DamageCell(p,voxel,damage,removed);}return Complete(removed,extractDetached);
        }

        private void DamageCell(Int3 p,Voxel voxel,float damage,List<Int3> removed){voxel.Health-=damage;if(voxel.Health<=0){voxel=default;removed.Add(p);}Grid.Set(p,voxel);}
        private DestructionResult Complete(List<Int3> removed,bool extractDetached){var fragments=extractDetached?ExtractDetached():new List<VoxelFragment>();var result=new DestructionResult(removed,fragments);Destroyed?.Invoke(result);return result;}
        private static int ClampCell(int value,int size)=>System.Math.Max(0,System.Math.Min(size-1,value));

        public List<VoxelFragment> ExtractDetached()
        {
            var supported=new bool[Grid.Width*Grid.Height*Grid.Depth];var queue=new Queue<Int3>();
            for(var z=0;z<Grid.Depth;z++)for(var y=0;y<Grid.Height;y++)for(var x=0;x<Grid.Width;x++){var p=new Int3(x,y,z);var v=Grid.Get(p);if(v.IsSolid&&v.Anchored){supported[Grid.Index(p)]=true;queue.Enqueue(p);}}
            Flood(queue,supported);
            var visited=(bool[])supported.Clone();var fragments=new List<VoxelFragment>();
            for(var z=0;z<Grid.Depth;z++)for(var y=0;y<Grid.Height;y++)for(var x=0;x<Grid.Width;x++)
            {
                var start=new Int3(x,y,z);if(visited[Grid.Index(start)]||!Grid.Get(start).IsSolid)continue;
                var cells=new List<Int3>();var component=new Queue<Int3>();component.Enqueue(start);visited[Grid.Index(start)]=true;float mass=0;var weighted=Vec3.Zero;
                while(component.Count>0){var p=component.Dequeue();cells.Add(p);var v=Grid.Get(p);var cellMass=Grid.GetMaterial(v.MaterialId).Density*Grid.VoxelSize*Grid.VoxelSize*Grid.VoxelSize;mass+=cellMass;weighted+=Grid.CellCenter(p)*cellMass;foreach(var delta in Neighbors){var n=p+delta;if(Grid.Contains(n)&&!visited[Grid.Index(n)]&&Grid.Get(n).IsSolid){visited[Grid.Index(n)]=true;component.Enqueue(n);}}}
                if(cells.Count>=MinimumFragmentSize){fragments.Add(new VoxelFragment(cells,mass,weighted/mass));foreach(var p in cells)Grid.Set(p,default);}
            }
            return fragments;
        }
        private void Flood(Queue<Int3> queue,bool[] marked){while(queue.Count>0){var p=queue.Dequeue();foreach(var d in Neighbors){var n=p+d;if(Grid.Contains(n)&&!marked[Grid.Index(n)]&&Grid.Get(n).IsSolid){marked[Grid.Index(n)]=true;queue.Enqueue(n);}}}}
    }
}
