using System.Collections.Generic;
using VoxelDestruct.Math;

namespace VoxelDestruct.Voxels
{
    public sealed class VoxelMeshData
    {
        public List<Vec3> Vertices{get;}=new List<Vec3>(); public List<Vec3> Normals{get;}=new List<Vec3>(); public List<int> Triangles{get;}=new List<int>();
    }
    /// <summary>Generates only exposed faces. The simple format is portable and can feed Unity, Godot or custom renderers.</summary>
    public static class VoxelMesher
    {
        private static readonly Int3[] Directions={new Int3(1,0,0),new Int3(-1,0,0),new Int3(0,1,0),new Int3(0,-1,0),new Int3(0,0,1),new Int3(0,0,-1)};
        private static readonly Vec3[] Normals={new Vec3(1,0,0),new Vec3(-1,0,0),new Vec3(0,1,0),new Vec3(0,-1,0),new Vec3(0,0,1),new Vec3(0,0,-1)};
        private static readonly int[,] CornerIndices={{1,3,7,5},{0,4,6,2},{2,6,7,3},{0,1,5,4},{4,5,7,6},{0,2,3,1}};
        private static readonly Vec3[] Corners={new Vec3(0,0,0),new Vec3(1,0,0),new Vec3(0,1,0),new Vec3(1,1,0),new Vec3(0,0,1),new Vec3(1,0,1),new Vec3(0,1,1),new Vec3(1,1,1)};
        public static VoxelMeshData Build(VoxelGrid grid)
        {
            var mesh=new VoxelMeshData();
            for(var z=0;z<grid.Depth;z++)for(var y=0;y<grid.Height;y++)for(var x=0;x<grid.Width;x++){var p=new Int3(x,y,z);if(!grid.Get(p).IsSolid)continue;for(var face=0;face<6;face++){var neighbor=p+Directions[face];if(grid.Contains(neighbor)&&grid.Get(neighbor).IsSolid)continue;var first=mesh.Vertices.Count;var origin=new Vec3(x,y,z)*grid.VoxelSize;for(var i=0;i<4;i++){mesh.Vertices.Add(origin+Corners[CornerIndices[face,i]]*grid.VoxelSize);mesh.Normals.Add(Normals[face]);}mesh.Triangles.Add(first);mesh.Triangles.Add(first+1);mesh.Triangles.Add(first+2);mesh.Triangles.Add(first);mesh.Triangles.Add(first+2);mesh.Triangles.Add(first+3);}}
            return mesh;
        }
    }
}
