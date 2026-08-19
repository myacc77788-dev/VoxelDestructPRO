using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;
using VoxelDestruct.Math;
using VoxelDestruct.Voxels;

namespace VoxelDestruct.Unity
{
    [DisallowMultipleComponent,RequireComponent(typeof(MeshFilter),typeof(MeshRenderer),typeof(MeshCollider))]
    public sealed class VoxelDestructBody:MonoBehaviour
    {
        [SerializeField] private Vector3Int size=new Vector3Int(12,8,6);
        [SerializeField,Min(.01f)] private float voxelSize=.5f;
        [SerializeField,Min(.01f)] private float durability=10;
        [SerializeField,Min(.01f)] private float density=1;
        [SerializeField] private bool anchorBottom=true;
        [SerializeField] private Material fragmentMaterial;
        private VoxelGrid _grid;private DestructionEngine _engine;private Mesh _mesh;
        public VoxelGrid Grid=>_grid;

        private void Awake(){Initialize();}
        public void Initialize()
        {
            size=new Vector3Int(Mathf.Max(1,size.x),Mathf.Max(1,size.y),Mathf.Max(1,size.z));
            _grid=new VoxelGrid(size.x,size.y,size.z,voxelSize);_grid.RegisterMaterial(new VoxelMaterial(1,durability,density));
            for(var z=0;z<size.z;z++)for(var y=0;y<size.y;y++)for(var x=0;x<size.x;x++)_grid.Set(new Int3(x,y,z),new Voxel{MaterialId=1,Health=durability,Anchored=anchorBottom&&y==0});
            _engine=new DestructionEngine(_grid);RebuildMesh();
        }
        public DestructionResult DamageWorld(Vector3 worldPoint,float radius,float amount)
        {
            if(_engine==null)Initialize();var local=transform.InverseTransformPoint(worldPoint).ToCore();var result=_engine.ApplyRadialDamage(local,radius,amount,true);RebuildMesh();foreach(var fragment in result.DetachedFragments)SpawnFragment(fragment);return result;
        }
        private void RebuildMesh()
        {
            var data=VoxelMesher.Build(_grid);if(_mesh!=null)Destroy(_mesh);_mesh=ToMesh(data,"Voxel body");GetComponent<MeshFilter>().sharedMesh=_mesh;var collider=GetComponent<MeshCollider>();collider.sharedMesh=null;collider.sharedMesh=_mesh;
        }
        private void SpawnFragment(VoxelFragment fragment)
        {
            var data=BuildFragmentMesh(fragment.Cells,voxelSize);var go=new GameObject("Voxel fragment");go.transform.SetPositionAndRotation(transform.position,transform.rotation);go.transform.localScale=transform.lossyScale;
            var filter=go.AddComponent<MeshFilter>();var renderer=go.AddComponent<MeshRenderer>();filter.sharedMesh=ToMesh(data,"Voxel fragment");renderer.sharedMaterial=fragmentMaterial!=null?fragmentMaterial:GetComponent<MeshRenderer>().sharedMaterial;
            // Unity limits convex MeshCollider hulls to 255 triangles. Use compound boxes above that limit.
            if(data.Triangles.Count/3<=255){var collider=go.AddComponent<MeshCollider>();collider.sharedMesh=filter.sharedMesh;collider.convex=true;}
            else foreach(var p in fragment.Cells){var box=go.AddComponent<BoxCollider>();box.center=new Vector3((p.X+.5f)*voxelSize,(p.Y+.5f)*voxelSize,(p.Z+.5f)*voxelSize);box.size=Vector3.one*voxelSize;}
            var body=go.AddComponent<Rigidbody>();body.mass=Mathf.Max(.001f,fragment.Mass);
        }
        private static VoxelMeshData BuildFragmentMesh(IReadOnlyList<Int3> cells,float scale)
        {
            var set=new HashSet<Int3>(cells);var data=new VoxelMeshData();var dirs=new[]{new Int3(1,0,0),new Int3(-1,0,0),new Int3(0,1,0),new Int3(0,-1,0),new Int3(0,0,1),new Int3(0,0,-1)};var normals=new[]{new Vec3(1,0,0),new Vec3(-1,0,0),new Vec3(0,1,0),new Vec3(0,-1,0),new Vec3(0,0,1),new Vec3(0,0,-1)};var corners=new[]{new Vec3(0,0,0),new Vec3(1,0,0),new Vec3(0,1,0),new Vec3(1,1,0),new Vec3(0,0,1),new Vec3(1,0,1),new Vec3(0,1,1),new Vec3(1,1,1)};int[,] indices={{1,3,7,5},{0,4,6,2},{2,6,7,3},{0,1,5,4},{4,5,7,6},{0,2,3,1}};
            foreach(var p in cells)for(var f=0;f<6;f++){if(set.Contains(p+dirs[f]))continue;var first=data.Vertices.Count;var origin=new Vec3(p.X,p.Y,p.Z)*scale;for(var i=0;i<4;i++){data.Vertices.Add(origin+corners[indices[f,i]]*scale);data.Normals.Add(normals[f]);}data.Triangles.Add(first);data.Triangles.Add(first+1);data.Triangles.Add(first+2);data.Triangles.Add(first);data.Triangles.Add(first+2);data.Triangles.Add(first+3);}return data;
        }
        private static Mesh ToMesh(VoxelMeshData data,string meshName)
        {var mesh=new Mesh{name=meshName,indexFormat=data.Vertices.Count>65535?IndexFormat.UInt32:IndexFormat.UInt16};var vertices=new Vector3[data.Vertices.Count];var normals=new Vector3[data.Normals.Count];for(var i=0;i<vertices.Length;i++)vertices[i]=data.Vertices[i].ToUnity();for(var i=0;i<normals.Length;i++)normals[i]=data.Normals[i].ToUnity();mesh.vertices=vertices;mesh.normals=normals;mesh.triangles=data.Triangles.ToArray();mesh.RecalculateBounds();return mesh;}
    }
}
