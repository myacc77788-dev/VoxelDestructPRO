using UnityEngine;

namespace VoxelDestruct.Unity
{
    /// <summary>Attach to a projectile. On impact it damages a VoxelDestructBody and destroys itself.</summary>
    public sealed class VoxelDamageProjectile:MonoBehaviour
    {
        [Min(.01f)] public float Radius=1.5f;[Min(0)] public float Damage=20;public bool DestroyOnImpact=true;
        private void OnCollisionEnter(Collision collision)
        {var target=collision.collider.GetComponentInParent<VoxelDestructBody>();if(target!=null){var point=collision.contactCount>0?collision.GetContact(0).point:transform.position;target.DamageWorld(point,Radius,Damage);}if(DestroyOnImpact)Destroy(gameObject);}
    }
}
