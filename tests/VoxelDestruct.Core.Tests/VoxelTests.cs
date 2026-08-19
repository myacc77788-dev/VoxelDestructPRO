using VoxelDestruct.Math;
using VoxelDestruct.Voxels;
using Xunit;

public sealed class VoxelTests
{
    [Fact] public void DamageRemovesCellsAndProducesPortableMesh()
    {
        var grid=NewGrid(3,3,3);grid.Fill(new Int3(0,0,0),new Int3(2,2,2),1,true);var engine=new DestructionEngine(grid);var result=engine.ApplyRadialDamage(grid.CellCenter(new Int3(1,1,1)),.6f,100,false);
        Assert.Single(result.RemovedCells);Assert.Equal(26,grid.SolidCount);var mesh=VoxelMesher.Build(grid);Assert.NotEmpty(mesh.Vertices);Assert.Equal(0,mesh.Triangles.Count%3);
    }
    [Fact] public void UnsupportedComponentBecomesFragment()
    {
        var grid=NewGrid(3,2,1);grid.Set(new Int3(0,0,0),new Voxel{MaterialId=1,Health=10,Anchored=true});grid.Set(new Int3(2,1,0),new Voxel{MaterialId=1,Health=10});var fragments=new DestructionEngine(grid).ExtractDetached();
        Assert.Single(fragments);Assert.Single(fragments[0].Cells);Assert.Equal(1,grid.SolidCount);
    }
    [Fact] public void ConnectedVoxelsRemainWhenAnyCellIsAnchored()
    {var grid=NewGrid(1,3,1);grid.Fill(new Int3(0,0,0),new Int3(0,2,0),1);var root=grid.Get(new Int3(0,0,0));root.Anchored=true;grid.Set(new Int3(0,0,0),root);Assert.Empty(new DestructionEngine(grid).ExtractDetached());Assert.Equal(3,grid.SolidCount);}
    [Fact] public void BoxDamageOnlyTouchesRequestedCells()
    {var grid=NewGrid(4,1,1);grid.Fill(new Int3(0,0,0),new Int3(3,0,0),1,true);var result=new DestructionEngine(grid).ApplyBoxDamage(new Vec3(1.01f,0,0),new Vec3(1.99f,.9f,.9f),20,false);Assert.Single(result.RemovedCells);Assert.Equal(new Int3(1,0,0),result.RemovedCells[0]);Assert.Equal(3,grid.SolidCount);}
    [Fact] public void OutOfBoundsBoxDamageDoesNotClampOntoEdge()
    {var grid=NewGrid(2,1,1);grid.Fill(new Int3(0,0,0),new Int3(1,0,0),1,true);new DestructionEngine(grid).ApplyBoxDamage(new Vec3(-4,0,0),new Vec3(-2,.5f,.5f),20,false);Assert.Equal(2,grid.SolidCount);}
    private static VoxelGrid NewGrid(int x,int y,int z){var grid=new VoxelGrid(x,y,z);grid.RegisterMaterial(new VoxelMaterial(1,10,2));return grid;}
}
