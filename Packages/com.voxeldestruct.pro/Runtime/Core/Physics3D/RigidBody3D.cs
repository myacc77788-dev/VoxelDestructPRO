using System;
using VoxelDestruct.Math;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics3D
{
    public sealed class RigidBody3D
    {
        private Quat _rotation=Quat.Identity;
        internal RigidBody3D(int id,Shape3D shape,BodyType type,float mass)
        {Id=id;Shape=shape??throw new ArgumentNullException(nameof(shape));Type=type;Mass=type==BodyType.Dynamic?MathF.Max(mass,1e-6f):0;InverseMass=Mass>0?1/Mass:0;LocalInverseInertia=shape.InverseInertia(Mass);}
        public int Id{get;} public Shape3D Shape{get;} public BodyType Type{get;}
        public Vec3 Position{get;set;} public Vec3 Velocity{get;set;}
        public Quat Rotation{get=>_rotation;set=>_rotation=value.Normalized;} public Vec3 AngularVelocity{get;set;}
        public float Mass{get;} public float InverseMass{get;} internal Vec3 LocalInverseInertia{get;}
        public float Restitution{get;set;}=.1f; public float Friction{get;set;}=.6f; public float LinearDamping{get;set;}=.02f; public float AngularDamping{get;set;}=.05f;
        /// <summary>Category and mask bits allow inexpensive collision filtering.</summary>
        public uint CollisionLayer{get;set;}=1; public uint CollisionMask{get;set;}=uint.MaxValue;
        /// <summary>Triggers emit lifecycle events without applying impulses.</summary>
        public bool IsTrigger{get;set;}
        public bool IsSleeping{get;internal set;} internal float SleepTime; internal Vec3 Force;internal Vec3 Torque;
        public void AddForce(Vec3 force){Force+=force;Wake();}
        public void AddTorque(Vec3 torque){Torque+=torque;Wake();}
        public void AddImpulse(Vec3 impulse){if(Type==BodyType.Dynamic){Velocity+=impulse*InverseMass;Wake();}}
        public void AddImpulse(Vec3 impulse,Vec3 worldPoint){if(Type!=BodyType.Dynamic)return;Velocity+=impulse*InverseMass;AngularVelocity+=ApplyInverseInertia(Vec3.Cross(worldPoint-Position,impulse));Wake();}
        public void Wake(){IsSleeping=false;SleepTime=0;}
        internal Vec3 ApplyInverseInertia(Vec3 worldVector){if(Type!=BodyType.Dynamic)return Vec3.Zero;var local=Rotation.InverseRotate(worldVector);return Rotation.Rotate(Vec3.Multiply(local,LocalInverseInertia));}
    }
    public readonly struct Contact3D
    {
        public readonly RigidBody3D A,B; public readonly Vec3 Normal,Point; public readonly float Penetration;
        public Contact3D(RigidBody3D a,RigidBody3D b,Vec3 normal,Vec3 point,float penetration){A=a;B=b;Normal=normal;Point=point;Penetration=penetration;}
    }
}
