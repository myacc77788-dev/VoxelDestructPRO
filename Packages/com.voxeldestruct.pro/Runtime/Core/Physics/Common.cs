using System;

namespace VoxelDestruct.Physics
{
    public enum BodyType { Static, Dynamic, Kinematic }

    public sealed class PhysicsSettings
    {
        public float FixedDeltaTime { get; set; } = 1f / 60f;
        public int VelocityIterations { get; set; } = 8;
        public int MaxSubSteps { get; set; } = 8;
        public float PositionCorrection { get; set; } = 0.8f;
        public float PenetrationSlop { get; set; } = 0.005f;
        public bool EnableSleeping { get; set; } = true;
        public float SleepVelocity { get; set; } = 0.03f;
        public float SleepDelay { get; set; } = 0.5f;

        internal void Validate()
        {
            if (FixedDeltaTime <= 0 || FixedDeltaTime > 1) throw new ArgumentOutOfRangeException(nameof(FixedDeltaTime));
            if (VelocityIterations < 1 || VelocityIterations > 100) throw new ArgumentOutOfRangeException(nameof(VelocityIterations));
            if (MaxSubSteps < 1) throw new ArgumentOutOfRangeException(nameof(MaxSubSteps));
        }
    }
}
