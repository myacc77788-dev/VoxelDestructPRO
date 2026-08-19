using System;
using System.Collections.Generic;
using VoxelDestruct.Math;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics3D
{
    /// <summary>Fixed-step 3D impulse world with filtering, triggers, queries and sweep-and-prune broad phase.</summary>
    public sealed class PhysicsWorld3D
    {
        private readonly List<RigidBody3D> _bodies=new List<RigidBody3D>();
        private readonly List<Contact3D> _contacts=new List<Contact3D>();
        private Dictionary<long,Contact3D> _previousContacts=new Dictionary<long,Contact3D>();
        private int _nextId=1;private float _accumulator;
        public PhysicsWorld3D(PhysicsSettings? settings=null){Settings=settings??new PhysicsSettings();Settings.Validate();}
        public PhysicsSettings Settings{get;} public Vec3 Gravity{get;set;}=new Vec3(0,-9.81f,0);
        public IReadOnlyList<RigidBody3D> Bodies=>_bodies; public IReadOnlyList<Contact3D> Contacts=>_contacts;
        public int BroadPhasePairCount{get;private set;}
        public event Action<Contact3D>? ContactStarted; public event Action<Contact3D>? ContactPersisted; public event Action<RigidBody3D,RigidBody3D>? ContactEnded;
        public RigidBody3D CreateBody(Shape3D shape,BodyType type=BodyType.Dynamic,float mass=1){var b=new RigidBody3D(_nextId++,shape,type,mass);_bodies.Add(b);return b;}
        public bool RemoveBody(RigidBody3D body)=>_bodies.Remove(body);
        /// <summary>Returns bodies whose broad-phase bounds overlap an area and match the supplied layer mask.</summary>
        public List<RigidBody3D> Query(Aabb3 area,uint layerMask=uint.MaxValue){var result=new List<RigidBody3D>();foreach(var body in _bodies)if((body.CollisionLayer&layerMask)!=0&&body.Shape.Bounds(body.Position).Overlaps(area))result.Add(body);return result;}
        public int Update(float elapsed)
        {if(elapsed<0)throw new ArgumentOutOfRangeException(nameof(elapsed));_accumulator+=MathF.Min(elapsed,Settings.FixedDeltaTime*Settings.MaxSubSteps);var n=0;while(_accumulator>=Settings.FixedDeltaTime&&n<Settings.MaxSubSteps){Step(Settings.FixedDeltaTime);_accumulator-=Settings.FixedDeltaTime;n++;}return n;}
        public void Step(float dt)
        {
            if(dt<=0)throw new ArgumentOutOfRangeException(nameof(dt));
            foreach(var b in _bodies)if(b.Type==BodyType.Dynamic&&!b.IsSleeping){b.Velocity+=(Gravity+b.Force*b.InverseMass)*dt;b.Velocity*=1/(1+b.LinearDamping*dt);b.Position+=b.Velocity*dt;b.Force=Vec3.Zero;}
            BuildContacts();for(var i=0;i<Settings.VelocityIterations;i++)foreach(var c in _contacts)if(!c.A.IsTrigger&&!c.B.IsTrigger)Solve(c);
            foreach(var c in _contacts)if(!c.A.IsTrigger&&!c.B.IsTrigger)Correct(c);Sleep(dt);
        }
        private void BuildContacts()
        {
            _contacts.Clear();var current=new Dictionary<long,Contact3D>();var candidates=SweepBroadPhase3D.Build(_bodies);BroadPhasePairCount=candidates.Count;
            foreach(var pair in candidates)if(Collision3D.TryContact(pair.A,pair.B,out var contact)){_contacts.Add(contact);var key=PairKey(pair.A.Id,pair.B.Id);current[key]=contact;if(_previousContacts.ContainsKey(key))ContactPersisted?.Invoke(contact);else ContactStarted?.Invoke(contact);var relative=pair.B.Velocity-pair.A.Velocity;var wakeThreshold=Settings.SleepVelocity*Settings.SleepVelocity;if(!pair.A.IsTrigger&&!pair.B.IsTrigger&&relative.LengthSquared>wakeThreshold){if(pair.A.IsSleeping)pair.A.Wake();if(pair.B.IsSleeping)pair.B.Wake();}}
            foreach(var item in _previousContacts)if(!current.ContainsKey(item.Key))ContactEnded?.Invoke(item.Value.A,item.Value.B);_previousContacts=current;
        }
        private static void Solve(Contact3D c)
        {
            var inv=c.A.InverseMass+c.B.InverseMass;if(inv<=0)return;var rv=c.B.Velocity-c.A.Velocity;var speed=Vec3.Dot(rv,c.Normal);if(speed>0)return;
            var j=-(1+MathF.Min(c.A.Restitution,c.B.Restitution))*speed/inv;Apply(c,c.Normal*j);
            rv=c.B.Velocity-c.A.Velocity;var tangent=(rv-c.Normal*Vec3.Dot(rv,c.Normal)).Normalized;var jt=-Vec3.Dot(rv,tangent)/inv;var mu=MathF.Sqrt(c.A.Friction*c.B.Friction);jt=MathF.Max(-j*mu,MathF.Min(j*mu,jt));Apply(c,tangent*jt);
        }
        private static void Apply(Contact3D c,Vec3 impulse){if(c.A.Type==BodyType.Dynamic)c.A.Velocity-=impulse*c.A.InverseMass;if(c.B.Type==BodyType.Dynamic)c.B.Velocity+=impulse*c.B.InverseMass;}
        private void Correct(Contact3D c){var inv=c.A.InverseMass+c.B.InverseMass;if(inv<=0)return;var correction=c.Normal*(MathF.Max(c.Penetration-Settings.PenetrationSlop,0)*Settings.PositionCorrection/inv);if(c.A.Type==BodyType.Dynamic)c.A.Position-=correction*c.A.InverseMass;if(c.B.Type==BodyType.Dynamic)c.B.Position+=correction*c.B.InverseMass;}
        private void Sleep(float dt){if(!Settings.EnableSleeping)return;var t=Settings.SleepVelocity*Settings.SleepVelocity;foreach(var b in _bodies)if(b.Type==BodyType.Dynamic){if(b.Velocity.LengthSquared<t){b.SleepTime+=dt;if(b.SleepTime>=Settings.SleepDelay){b.IsSleeping=true;b.Velocity=Vec3.Zero;}}else b.SleepTime=0;}}
        private static long PairKey(int a,int b)=>((long)System.Math.Min(a,b)<<32)|(uint)System.Math.Max(a,b);
    }
}
