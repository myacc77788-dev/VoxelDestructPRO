using System;
using System.Collections.Generic;
using VoxelDestruct.Math;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics2D
{
    /// <summary>Fixed-step impulse world with sweep-and-prune broad phase and contact lifecycle events.</summary>
    public sealed class PhysicsWorld2D
    {
        private readonly List<RigidBody2D> _bodies = new List<RigidBody2D>();
        private readonly List<Contact2D> _contacts = new List<Contact2D>();
        private Dictionary<long, Contact2D> _previousContacts = new Dictionary<long, Contact2D>();
        private float _accumulator;
        private int _nextId = 1;
        public PhysicsWorld2D(PhysicsSettings? settings=null) { Settings=settings??new PhysicsSettings(); Settings.Validate(); }
        public PhysicsSettings Settings { get; }
        public Vec2 Gravity { get; set; } = new Vec2(0,-9.81f);
        public IReadOnlyList<RigidBody2D> Bodies => _bodies;
        public IReadOnlyList<Contact2D> Contacts => _contacts;
        public int BroadPhasePairCount { get; private set; }
        public event Action<Contact2D>? ContactStarted;
        public event Action<Contact2D>? ContactPersisted;
        public event Action<RigidBody2D,RigidBody2D>? ContactEnded;

        public RigidBody2D CreateBody(Shape2D shape,BodyType type=BodyType.Dynamic,float mass=1)
        { var body=new RigidBody2D(_nextId++,shape,type,mass); _bodies.Add(body); return body; }
        public bool RemoveBody(RigidBody2D body)=>_bodies.Remove(body);

        /// <summary>Returns bodies whose broad-phase bounds overlap an area and match the supplied layer mask.</summary>
        public List<RigidBody2D> Query(Aabb2 area,uint layerMask=uint.MaxValue)
        {var result=new List<RigidBody2D>();foreach(var body in _bodies)if((body.CollisionLayer&layerMask)!=0&&body.Shape.Bounds(body.Position).Overlaps(area))result.Add(body);return result;}

        /// <returns>Number of fixed simulation steps performed.</returns>
        public int Update(float elapsedSeconds)
        {
            if(elapsedSeconds<0) throw new ArgumentOutOfRangeException(nameof(elapsedSeconds));
            _accumulator += MathF.Min(elapsedSeconds,Settings.FixedDeltaTime*Settings.MaxSubSteps);
            var steps=0;
            while(_accumulator>=Settings.FixedDeltaTime && steps<Settings.MaxSubSteps)
            { Step(Settings.FixedDeltaTime); _accumulator-=Settings.FixedDeltaTime; steps++; }
            return steps;
        }

        public void Step(float dt)
        {
            if(dt<=0) throw new ArgumentOutOfRangeException(nameof(dt));
            foreach(var b in _bodies)
            {
                if(b.Type!=BodyType.Dynamic||b.IsSleeping) continue;
                b.Velocity += (Gravity+b.Force*b.InverseMass)*dt;
                b.AngularVelocity += b.Torque*b.InverseInertia*dt;
                b.Velocity *= 1f/(1f+b.LinearDamping*dt);
                b.Position += b.Velocity*dt;
                b.Rotation += b.AngularVelocity*dt;
                b.Force=Vec2.Zero; b.Torque=0;
            }
            BuildContacts();
            for(var iteration=0;iteration<Settings.VelocityIterations;iteration++) foreach(var c in _contacts) if(!c.A.IsTrigger&&!c.B.IsTrigger) SolveVelocity(c);
            foreach(var c in _contacts) if(!c.A.IsTrigger&&!c.B.IsTrigger) CorrectPosition(c);
            UpdateSleeping(dt);
        }

        private void BuildContacts()
        {
            _contacts.Clear();var current=new Dictionary<long,Contact2D>();var candidates=SweepBroadPhase2D.Build(_bodies);BroadPhasePairCount=candidates.Count;
            foreach(var pair in candidates) if(Collision2D.TryContact(pair.A,pair.B,out var contact))
            {
                _contacts.Add(contact);var key=PairKey(pair.A.Id,pair.B.Id);current[key]=contact;
                if(_previousContacts.ContainsKey(key))ContactPersisted?.Invoke(contact);else ContactStarted?.Invoke(contact);
                var relative=pair.B.Velocity-pair.A.Velocity;var wakeThreshold=Settings.SleepVelocity*Settings.SleepVelocity;
                if(!pair.A.IsTrigger&&!pair.B.IsTrigger&&relative.LengthSquared>wakeThreshold){if(pair.A.IsSleeping)pair.A.Wake();if(pair.B.IsSleeping)pair.B.Wake();}
            }
            foreach(var item in _previousContacts)if(!current.ContainsKey(item.Key))ContactEnded?.Invoke(item.Value.A,item.Value.B);
            _previousContacts=current;
        }

        private static void SolveVelocity(Contact2D c)
        {
            var ra=c.Point-c.A.Position; var rb=c.Point-c.B.Position;
            var va=c.A.Velocity+Cross(c.A.AngularVelocity,ra); var vb=c.B.Velocity+Cross(c.B.AngularVelocity,rb);
            var rv=vb-va; var normalSpeed=Vec2.Dot(rv,c.Normal); if(normalSpeed>0)return;
            var raCross=Vec2.Cross(ra,c.Normal); var rbCross=Vec2.Cross(rb,c.Normal);
            var invMass=c.A.InverseMass+c.B.InverseMass+raCross*raCross*c.A.InverseInertia+rbCross*rbCross*c.B.InverseInertia;
            if(invMass<=0)return;
            var restitution=MathF.Min(c.A.Restitution,c.B.Restitution);
            var j=-(1+restitution)*normalSpeed/invMass;
            Apply(c,c.Normal*j,ra,rb);
            va=c.A.Velocity+Cross(c.A.AngularVelocity,ra); vb=c.B.Velocity+Cross(c.B.AngularVelocity,rb); rv=vb-va;
            var tangent=(rv-c.Normal*Vec2.Dot(rv,c.Normal)).Normalized;
            var jt=-Vec2.Dot(rv,tangent)/invMass;
            var mu=MathF.Sqrt(c.A.Friction*c.B.Friction); jt=MathF.Max(-j*mu,MathF.Min(j*mu,jt));
            Apply(c,tangent*jt,ra,rb);
        }
        private static void Apply(Contact2D c,Vec2 impulse,Vec2 ra,Vec2 rb)
        {
            if(c.A.Type==BodyType.Dynamic){c.A.Velocity-=impulse*c.A.InverseMass;c.A.AngularVelocity-=Vec2.Cross(ra,impulse)*c.A.InverseInertia;}
            if(c.B.Type==BodyType.Dynamic){c.B.Velocity+=impulse*c.B.InverseMass;c.B.AngularVelocity+=Vec2.Cross(rb,impulse)*c.B.InverseInertia;}
        }
        private void CorrectPosition(Contact2D c)
        {
            var inv=c.A.InverseMass+c.B.InverseMass;if(inv<=0)return;
            var amount=MathF.Max(c.Penetration-Settings.PenetrationSlop,0)*Settings.PositionCorrection/inv;
            var correction=c.Normal*amount;
            if(c.A.Type==BodyType.Dynamic)c.A.Position-=correction*c.A.InverseMass;
            if(c.B.Type==BodyType.Dynamic)c.B.Position+=correction*c.B.InverseMass;
        }
        private void UpdateSleeping(float dt)
        {
            if(!Settings.EnableSleeping)return;
            var threshold=Settings.SleepVelocity*Settings.SleepVelocity;
            foreach(var b in _bodies) if(b.Type==BodyType.Dynamic)
            { if(b.Velocity.LengthSquared<threshold&&MathF.Abs(b.AngularVelocity)<Settings.SleepVelocity){b.SleepTime+=dt;if(b.SleepTime>=Settings.SleepDelay){b.IsSleeping=true;b.Velocity=Vec2.Zero;b.AngularVelocity=0;}}else b.SleepTime=0; }
        }
        private static Vec2 Cross(float scalar,Vec2 v)=>new Vec2(-scalar*v.Y,scalar*v.X);
        private static long PairKey(int a,int b)=>((long)System.Math.Min(a,b)<<32)|(uint)System.Math.Max(a,b);
    }
}
