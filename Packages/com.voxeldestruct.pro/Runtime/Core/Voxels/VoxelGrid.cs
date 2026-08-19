using System;
using System.Collections.Generic;
using VoxelDestruct.Math;

namespace VoxelDestruct.Voxels
{
    public readonly struct VoxelMaterial
    {
        public readonly ushort Id; public readonly float Durability; public readonly float Density;
        public VoxelMaterial(ushort id,float durability,float density=1){if(id==0)throw new ArgumentOutOfRangeException(nameof(id),"Zero is reserved for empty space.");if(durability<=0||density<=0)throw new ArgumentOutOfRangeException(nameof(durability));Id=id;Durability=durability;Density=density;}
    }
    public struct Voxel
    {
        public ushort MaterialId; public float Health; public bool Anchored;
        public bool IsSolid=>MaterialId!=0;
    }
    public sealed class VoxelGrid
    {
        private readonly Voxel[] _cells;
        private readonly Dictionary<ushort,VoxelMaterial> _materials=new Dictionary<ushort,VoxelMaterial>();
        public VoxelGrid(int width,int height,int depth,float voxelSize=1)
        {if(width<=0||height<=0||depth<=0)throw new ArgumentOutOfRangeException(nameof(width));if(voxelSize<=0)throw new ArgumentOutOfRangeException(nameof(voxelSize));Width=width;Height=height;Depth=depth;VoxelSize=voxelSize;_cells=new Voxel[checked(width*height*depth)];}
        public int Width{get;}public int Height{get;}public int Depth{get;}public float VoxelSize{get;}
        public IEnumerable<VoxelMaterial> Materials=>_materials.Values;
        public void RegisterMaterial(VoxelMaterial material)=>_materials[material.Id]=material;
        public VoxelMaterial GetMaterial(ushort id)=>_materials.TryGetValue(id,out var m)?m:throw new KeyNotFoundException($"Voxel material {id} is not registered.");
        public bool Contains(Int3 p)=>p.X>=0&&p.Y>=0&&p.Z>=0&&p.X<Width&&p.Y<Height&&p.Z<Depth;
        public Voxel Get(Int3 p){Ensure(p);return _cells[Index(p)];}
        public void Set(Int3 p,Voxel voxel){Ensure(p);if(voxel.MaterialId!=0&&!_materials.ContainsKey(voxel.MaterialId))throw new InvalidOperationException($"Register material {voxel.MaterialId} first.");_cells[Index(p)]=voxel;}
        public void Fill(Int3 min,Int3 maxInclusive,ushort materialId,bool anchored=false)
        {var m=GetMaterial(materialId);for(var z=min.Z;z<=maxInclusive.Z;z++)for(var y=min.Y;y<=maxInclusive.Y;y++)for(var x=min.X;x<=maxInclusive.X;x++)Set(new Int3(x,y,z),new Voxel{MaterialId=materialId,Health=m.Durability,Anchored=anchored});}
        public Vec3 CellCenter(Int3 p)=>new Vec3((p.X+.5f)*VoxelSize,(p.Y+.5f)*VoxelSize,(p.Z+.5f)*VoxelSize);
        public int SolidCount{get{var n=0;foreach(var v in _cells)if(v.IsSolid)n++;return n;}}
        internal int Index(Int3 p)=>(p.Z*Height+p.Y)*Width+p.X;
        private void Ensure(Int3 p){if(!Contains(p))throw new ArgumentOutOfRangeException(nameof(p),p,"Cell lies outside the grid.");}
    }
}
