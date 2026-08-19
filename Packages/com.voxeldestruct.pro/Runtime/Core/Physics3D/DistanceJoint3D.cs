using System;
using VoxelDestruct.Math;
using VoxelDestruct.Physics;

namespace VoxelDestruct.Physics3D
{
    /// <summary>Maintains a target distance between two body-local anchor points.</summary>
    public sealed class DistanceJoint3D
    {
        private float _restLength;private float _maxImpulse=float.MaxValue;
        internal DistanceJoint3D(RigidBody3D a,RigidBody3D b,Vec3 localAnchorA,Vec3 localAnchorB,float restLength)
        {A=a??throw new ArgumentNullException(nameof(a));B=b??throw new ArgumentNullException(nameof(b));LocalAnchorA=localAnchorA;LocalAnchorB=localAnchorB;RestLength=restLength>=0?restLength:(WorldAnchorB-WorldAnchorA).Length;}
        public RigidBody3D A{get;}public RigidBody3D B{get;}public Vec3 LocalAnchorA{get;set;}public Vec3 LocalAnchorB{get;set;}
        public float RestLength{get=>_restLength;set{if(value<0||float.IsNaN(value))throw new ArgumentOutOfRangeException(nameof(value));_restLength=value;}}
        /// <summary>Baumgarte stabilization factor; values around 0.1–0.3 are recommended.</summary>
        public float BiasFactor{get;set;}=.2f;
        public float MaxImpulse{get=>_maxImpulse;set{if(value<0||float.IsNaN(value))throw new ArgumentOutOfRangeException(nameof(value));_maxImpulse=value;}}
        public bool Enabled{get;set;}=true;
        public Vec3 WorldAnchorA=>A.Position+A.Rotation.Rotate(LocalAnchorA);
        public Vec3 WorldAnchorB=>B.Position+B.Rotation.Rotate(LocalAnchorB);
        internal void Solve(float dt)
        {
            if(!Enabled||dt<=0)return;var ra=A.Rotation.Rotate(LocalAnchorA);var rb=B.Rotation.Rotate(LocalAnchorB);var delta=(B.Position+rb)-(A.Position+ra);var length=delta.Length;if(length<1e-7f)return;var axis=delta/length;
            var relative=PointVelocity(B,rb)-PointVelocity(A,ra);var effective=EffectiveMass(A,ra,axis)+EffectiveMass(B,rb,axis);if(effective<=1e-8f)return;var bias=BiasFactor*(length-RestLength)/dt;var impulseMagnitude=-(Vec3.Dot(relative,axis)+bias)/effective;impulseMagnitude=MathF.Max(-MaxImpulse,MathF.Min(MaxImpulse,impulseMagnitude));var impulse=axis*impulseMagnitude;
            Apply(A,-impulse,ra);Apply(B,impulse,rb);
        }
        private static Vec3 PointVelocity(RigidBody3D body,Vec3 offset)=>body.Velocity+Vec3.Cross(body.AngularVelocity,offset);
        private static float EffectiveMass(RigidBody3D body,Vec3 offset,Vec3 axis)=>body.InverseMass+Vec3.Dot(axis,Vec3.Cross(body.ApplyInverseInertia(Vec3.Cross(offset,axis)),offset));
        private static void Apply(RigidBody3D body,Vec3 impulse,Vec3 offset){if(body.Type!=BodyType.Dynamic)return;body.Velocity+=impulse*body.InverseMass;body.AngularVelocity+=body.ApplyInverseInertia(Vec3.Cross(offset,impulse));if(body.IsSleeping)body.Wake();}
    }
}
