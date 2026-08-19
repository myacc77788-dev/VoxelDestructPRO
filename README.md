# VoxelDestructPRO

Кроссплатформенное ядро воксельного разрушения и базовой физики 2D/3D. Одна и та же реализация работает как **Unity UPM package** и как независимая **.NET-библиотека** для серверных, научных и игровых симуляций.

> Версия 0.1 — production foundation: стабильная архитектура и рабочий вертикальный срез. Это не замена PhysX/Havok во всех сценариях; поддерживаемые коллайдеры и ограничения перечислены ниже.

## Уже реализовано

- разрушаемая 3D-сетка: материалы, прочность, плотность и локальное здоровье;
- радиальный урон с falloff;
- анализ связности по 6 соседям, несущие (`Anchored`) воксели;
- отделение неподдерживаемых островов с массой и центром масс;
- независимый генератор surface mesh;
- Unity-компонент, обновляющий `Mesh`/`MeshCollider` и создающий физические обломки;
- 2D fixed-step physics: круги, AABB, гравитация, силы, импульсы, вращательная реакция, restitution, friction, damping, sleeping;
- 3D fixed-step physics: сферы, OBB, quaternion rotation, world-space inertia, angular impulses, friction, damping и sleeping;
- distance joints с локальными anchor points и стабилизацией;
- sweep-and-prune broad phase, collision layers/masks, triggers и полный жизненный цикл контактов;
- overlap queries для gameplay, серверных и научных симуляций;
- headless API без Unity-зависимостей;
- unit tests и CI.

## Установка в Unity

Поддерживается Unity 2021.3+.

1. Скопируйте `Packages/com.voxeldestruct.pro` в папку `Packages` вашего проекта, **или** добавьте Git URL через Package Manager:
   ```text
   https://github.com/myacc77788-dev/VoxelDestructPRO.git?path=/Packages/com.voxeldestruct.pro
   ```
2. Добавьте `VoxelDestructBody` на GameObject.
3. Назначьте материал его `MeshRenderer`.
4. Для теста добавьте `VoxelRaycastDamage` на камеру и запустите Play Mode.

При клике удаляются повреждённые воксели. Части, потерявшие связь с нижним якорным слоем, становятся Unity `Rigidbody` с convex mesh collider.

### Урон из своего кода

```csharp
using UnityEngine;
using VoxelDestruct.Unity;

public sealed class Explosion : MonoBehaviour
{
    public void Detonate(VoxelDestructBody target)
    {
        target.DamageWorld(transform.position, radius: 2.5f, amount: 50f);
    }
}
```

## Использование вне Unity

Проект `src/VoxelDestruct.Core` имеет target `netstandard2.1` и не зависит от Unity или сторонних библиотек.

```bash
dotnet build VoxelDestructPRO.sln -c Release
dotnet test VoxelDestructPRO.sln -c Release
```

```csharp
using VoxelDestruct.Math;
using VoxelDestruct.Voxels;

var grid = new VoxelGrid(32, 16, 32, voxelSize: 0.25f);
grid.RegisterMaterial(new VoxelMaterial(id: 1, durability: 100, density: 2.4f));
grid.Fill(new Int3(0, 0, 0), new Int3(31, 15, 31), materialId: 1);

// Несущий фундамент.
for (var z = 0; z < 32; z++)
for (var x = 0; x < 32; x++) {
    var p = new Int3(x, 0, z);
    var voxel = grid.Get(p);
    voxel.Anchored = true;
    grid.Set(p, voxel);
}

var destruction = new DestructionEngine(grid);
var result = destruction.ApplyRadialDamage(new Vec3(8, 2, 8), 2, 150);
Console.WriteLine($"Removed: {result.RemovedCells.Count}, fragments: {result.DetachedFragments.Count}");
```

### Собственная 3D-симуляция

```csharp
using VoxelDestruct.Math;
using VoxelDestruct.Physics;
using VoxelDestruct.Physics3D;

var world = new PhysicsWorld3D();
var floor = world.CreateBody(new BoxShape3D(new Vec3(20, .5f, 20)), BodyType.Static);
floor.Position = new Vec3(0, -.5f, 0);

var ball = world.CreateBody(new SphereShape(.5f), mass: 2);
ball.Position = new Vec3(0, 10, 0);
ball.Restitution = .4f;

// Вызывать из стабильного тика сервера/движка.
world.Step(1f / 60f);
```

`PhysicsWorld2D` имеет аналогичный API с `Vec2`, `CircleShape` и `BoxShape`.

## Ограничения 0.1

- 3D boxes используют quaternion orientation и 15-axis OBB SAT; convex hull/capsule формы ещё не добавлены.
- Joints, CCD, GJK/EPA, persistent manifolds и сетевой fixed-point режим ещё не реализованы.
- Broad phase использует sweep-and-prune по оси X; для сильно сгруппированных тысяч тел следующим шагом остаётся dynamic BVH.
- Unity создаёт один convex fragment mesh на остров; очень большие острова следует декомпозировать или чанковать.

Подробнее: [архитектура и контракт симуляции](docs/ARCHITECTURE.md) и честный [план приближения к PhysX](docs/PHYSX_PARITY.md).

## Roadmap

1. Chunked voxel storage, jobified meshing и dirty-region rebuild.
2. Dynamic AABB tree и allocation-free query buffers.
3. Capsule/convex hull, GJK/EPA и contact clipping.
4. Persistent contact manifolds, hinge/fixed joints и solver islands.
5. CCD, rollback snapshots, serializer и optional fixed-point backend.
6. Unity Jobs/Burst adapter, Godot binding и native C ABI при необходимости.

## License

MIT — см. [LICENSE](LICENSE).
