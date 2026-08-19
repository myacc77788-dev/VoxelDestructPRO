using System;
using VoxelDestruct.Math;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics2D
{
    public sealed class RigidBody2D
    {
        internal RigidBody2D(int id, Shape2D shape, BodyType type, float mass)
        {
            Id=id; Shape=shape ?? throw new ArgumentNullException(nameof(shape)); Type=type;
            Mass = type == BodyType.Dynamic ? MathF.Max(mass, 1e-6f) : 0;
            InverseMass = Mass > 0 ? 1f/Mass : 0;
            var inertia = shape.Inertia(Mass);
            InverseInertia = inertia > 0 ? 1f/inertia : 0;
        }
        public int Id { get; }
        public Shape2D Shape { get; }
        public BodyType Type { get; set; }
        public Vec2 Position { get; set; }
        public Vec2 Velocity { get; set; }
        public float Rotation { get; set; }
        public float AngularVelocity { get; set; }
        public float Mass { get; }
        public float InverseMass { get; }
        public float InverseInertia { get; }
        public float Restitution { get; set; } = 0.1f;
        public float Friction { get; set; } = 0.6f;
        public float LinearDamping { get; set; } = 0.02f;
        /// <summary>Category bits this body belongs to.</summary>
        public uint CollisionLayer { get; set; } = 1;
        /// <summary>Category bits this body accepts contacts from.</summary>
        public uint CollisionMask { get; set; } = uint.MaxValue;
        /// <summary>Triggers report contacts but do not apply physical impulses.</summary>
        public bool IsTrigger { get; set; }
        public bool IsSleeping { get; internal set; }
        internal float SleepTime;
        internal Vec2 Force;
        internal float Torque;
        public void AddForce(Vec2 force) { Force += force; Wake(); }
        public void AddTorque(float torque) { Torque += torque; Wake(); }
        public void AddImpulse(Vec2 impulse) { if (Type != BodyType.Dynamic) return; Velocity += impulse*InverseMass; Wake(); }
        public void Wake() { IsSleeping=false; SleepTime=0; }
    }

    public readonly struct Contact2D
    {
        public readonly RigidBody2D A, B;
        public readonly Vec2 Normal, Point;
        public readonly float Penetration;
        public Contact2D(RigidBody2D a,RigidBody2D b,Vec2 normal,Vec2 point,float penetration)
        { A=a; B=b; Normal=normal; Point=point; Penetration=penetration; }
    }
}
