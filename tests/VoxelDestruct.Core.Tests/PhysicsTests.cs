using VoxelDestruct.Math;
using VoxelDestruct.Physics;
using VoxelDestruct.Physics2D;
using VoxelDestruct.Physics3D;
using Xunit;

public sealed class PhysicsTests
{
    [Fact] public void TwoDimensionalSphereStopsOnFloor()
    {
        var world=new PhysicsWorld2D();var floor=world.CreateBody(new BoxShape(new Vec2(10,.5f)),BodyType.Static);floor.Position=new Vec2(0,-.5f);var ball=world.CreateBody(new CircleShape(.5f));ball.Position=new Vec2(0,3);
        for(var i=0;i<240;i++)world.Step(1f/60f);
        Assert.InRange(ball.Position.Y,.45f,.65f);
    }
    [Fact] public void ThreeDimensionalSphereCollisionCreatesContact()
    {
        var world=new PhysicsWorld3D();world.Gravity=Vec3.Zero;var a=world.CreateBody(new SphereShape(1));var b=world.CreateBody(new SphereShape(1));a.Position=Vec3.Zero;b.Position=new Vec3(1.5f,0,0);world.Step(1f/60f);Assert.Single(world.Contacts);Assert.True((b.Position-a.Position).Length>=1.5f);
    }
    [Fact] public void FixedUpdateCapsCatchUpWork()
    {var settings=new PhysicsSettings{MaxSubSteps=3};var world=new PhysicsWorld2D(settings);Assert.Equal(3,world.Update(10));}
    [Fact] public void TriggerReportsARealContactLifecycleWithoutResolution()
    {
        var world=new PhysicsWorld2D();world.Gravity=Vec2.Zero;var trigger=world.CreateBody(new CircleShape(1),BodyType.Kinematic);trigger.IsTrigger=true;var body=world.CreateBody(new CircleShape(1));body.Position=new Vec2(1,0);var started=0;var persisted=0;var ended=0;world.ContactStarted+=_=>started++;world.ContactPersisted+=_=>persisted++;world.ContactEnded+=(_,__)=>ended++;
        world.Step(1f/60);world.Step(1f/60);Assert.Equal(new Vec2(1,0),body.Position);body.Position=new Vec2(4,0);world.Step(1f/60);Assert.Equal(1,started);Assert.Equal(1,persisted);Assert.Equal(1,ended);
    }
    [Fact] public void LayersFilterBroadPhaseAndQueriesRespectMasks()
    {
        var world=new PhysicsWorld3D();world.Gravity=Vec3.Zero;var a=world.CreateBody(new SphereShape(1));var b=world.CreateBody(new SphereShape(1));a.CollisionLayer=1;a.CollisionMask=1;b.CollisionLayer=2;b.CollisionMask=2;world.Step(1f/60);Assert.Empty(world.Contacts);Assert.Equal(0,world.BroadPhasePairCount);var found=world.Query(new Aabb3(new Vec3(-2,-2,-2),new Vec3(2,2,2)),2);Assert.Single(found);Assert.Same(b,found[0]);
    }
}
