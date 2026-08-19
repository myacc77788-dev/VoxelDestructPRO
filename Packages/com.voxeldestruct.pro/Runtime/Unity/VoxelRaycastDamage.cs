using UnityEngine;

namespace VoxelDestruct.Unity
{
    /// <summary>Minimal desktop demo controller: left click damages the voxel body under the pointer.</summary>
    public sealed class VoxelRaycastDamage:MonoBehaviour
    {
        public Camera SourceCamera;public float Radius=1.5f;public float Damage=20;public float MaxDistance=500;
        private void Update(){if(!Input.GetMouseButtonDown(0))return;var cameraToUse=SourceCamera!=null?SourceCamera:Camera.main;if(cameraToUse==null)return;if(Physics.Raycast(cameraToUse.ScreenPointToRay(Input.mousePosition),out var hit,MaxDistance)){var target=hit.collider.GetComponentInParent<VoxelDestructBody>();if(target!=null)target.DamageWorld(hit.point,Radius,Damage);}}
    }
}
