using System;
using System.Collections.Generic;
using VoxelDestruct.Math;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics3D
{
    public sealed class PhysicsWorld3D
    {
        private readonly List<RigidBody3D> _bodies=new List<RigidBody3D>();
        private readonly List<Contact3D> _contacts=new List<Contact3D>();
        private int _nextId=1;private float _accumulator;
        public PhysicsWorld3D(PhysicsSettings? settings=null){Settings=settings??new PhysicsSettings();Settings.Validate();}
        public PhysicsSettings Settings{get;} public Vec3 Gravity{get;set;}=new Vec3(0,-9.81f,0);
        public IReadOnlyList<RigidBody3D> Bodies=>_bodies; public IReadOnlyList<Contact3D> Contacts=>_contacts;
        public event Action<Contact3D>? ContactStarted;
        public RigidBody3D CreateBody(Shape3D shape,BodyType type=BodyType.Dynamic,float mass=1){var b=new RigidBody3D(_nextId++,shape,type,mass);_bodies.Add(b);return b;}
        public bool RemoveBody(RigidBody3D body)=>_bodies.Remove(body);
        public int Update(float elapsed)
        {if(elapsed<0)throw new ArgumentOutOfRangeException(nameof(elapsed));_accumulator+=MathF.Min(elapsed,Settings.FixedDeltaTime*Settings.MaxSubSteps);var n=0;while(_accumulator>=Settings.FixedDeltaTime&&n<Settings.MaxSubSteps){Step(Settings.FixedDeltaTime);_accumulator-=Settings.FixedDeltaTime;n++;}return n;}
        public void Step(float dt)
        {
            if(dt<=0)throw new ArgumentOutOfRangeException(nameof(dt));
            foreach(var b in _bodies)if(b.Type==BodyType.Dynamic&&!b.IsSleeping){b.Velocity+=(Gravity+b.Force*b.InverseMass)*dt;b.Velocity*=1/(1+b.LinearDamping*dt);b.Position+=b.Velocity*dt;b.Force=Vec3.Zero;}
            _contacts.Clear();for(var i=0;i<_bodies.Count;i++)for(var j=i+1;j<_bodies.Count;j++){var a=_bodies[i];var b=_bodies[j];if(a.Type==BodyType.Static&&b.Type==BodyType.Static)continue;if(Collision3D.TryContact(a,b,out var c)){_contacts.Add(c);a.Wake();b.Wake();ContactStarted?.Invoke(c);}}
            for(var i=0;i<Settings.VelocityIterations;i++)foreach(var c in _contacts)Solve(c);
            foreach(var c in _contacts)Correct(c);Sleep(dt);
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
    }
}
