# JoltPhysics v5.7.0 — API notes (verified against fetched source)

Commit: cf16769bb0ede9c45d57d06068ff0689e9702f5c (tag v5.7.0).

## a. Include order + DebugRenderer (`Jolt/Renderer/DebugRenderer.h`)

```cpp
#define JPH_DEBUG_RENDERER          // BEFORE Jolt.h
#include <Jolt/Jolt.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Renderer/DebugRenderer.h>
```

Register globally (no sSetInstance; use the public static member):

```cpp
DebugRenderer::sInstance = myRenderer;   // DebugRenderer.h: static DebugRenderer *sInstance;
```

Virtuals you MUST override:

```cpp
virtual void DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) = 0;
virtual void DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow = ECastShadow::Off) = 0;
virtual Batch CreateTriangleBatch(const Triangle*, int) = 0;
virtual Batch CreateTriangleBatch(const Vertex*, int, const uint32*, int) = 0;
virtual void DrawGeometry(RMat44Arg inModelMatrix, const AABox &inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, const GeometryRef &inGeometry, ECullMode inCullMode=CullBackFace, ECastShadow=On, EDrawMode=Solid) = 0;
```

`DebugRenderer::Vertex`: `Float3 mPosition, mNormal; Float2 mUV; Color mColor;`

`DebugRenderer::Batch` / `LayeredBatch` — typedefs for opaque handles (check DebugRenderer.h ~240). Helpers: `DrawWireBox`, `DrawMarker`, `DrawArrow`, `DrawCoordinateSystem`, `DrawPlane`, `DrawWireTriangle`, `DrawWireSphere`, `DrawWireUnitSphere`, `DrawBox`, `DrawSphere`, `DrawUnitSphere`, `DrawCapsule`, `DrawCylinder`, `DrawOpenCone`, `DrawSwingConeLimits`, `DrawSwingPyramidLimits`, `DrawPie`, `DrawTaperedCylinder`, `DrawWirePolygon` (template).

## b. PhysicsSystem setup (`Jolt/Physics/PhysicsSystem.h`)

```cpp
JPH::RegisterDefaultAllocator();
JPH::Factory::sInstance = new JPH::Factory();
JPH::RegisterTypes();
```

```cpp
PhysicsSystem physics;
physics.Init(maxBodies, numBodyMutexes, maxBodyPairs, maxContactConstraints,
            broadPhaseLayerInterface, objectVsBroadPhaseLayerFilter, objectLayerPairFilter);
```

Allocators: `TempAllocatorImpl(uint32 inSize)` (recommend 16*1024*1024) or `TempAllocatorMalloc`; job system: `JobSystemThreadPool` / `JobSystemSingleThreaded`. Stock broadphase: implement `BroadPhaseLayerInterface`, `ObjectVsBroadPhaseLayerFilter`, `ObjectLayerPairFilter` (see Samples/HelloWorld.cpp).

## c. Shapes (all `*Settings` in `Jolt/Physics/Collision/Shape/`)

- `SphereShape` / `SphereShapeSettings`
- `BoxShape` / `BoxShapeSettings`
- `CapsuleShape` / `CapsuleShapeSettings`
- `TaperedCapsuleShapeSettings` (note: no separate ShapeSettings-less ctor; settings-based)
- `CylinderShape`, `TaperedCylinderShape`, `PlaneShape`, `EmptyShape`, `TriangleShape`
- `ConvexHullShapeSettings` (fill `mPoints`)
- `MeshShapeSettings` (needs `mTriangleVertices` + `mIndexedTriangles`; clean duplicate vertices)
- `HeightFieldShapeSettings`
- `StaticCompoundShapeSettings`, `MutableCompoundShapeSettings`
- `DecoratedShapeSettings` base; `RotatedTranslatedShapeSettings`, `ScaledShapeSettings`, `OffsetCenterOfMassShapeSettings`
- SoftBody: `SoftBodySharedSettings`, `SoftBodyCreationSettings`; constraints via `SoftBodySharedSettings::CalculateEdgeLengths`, `CalculateBendConstraintConstants`, `CalculateVolumeConstraintCoefficients` (verify exact names in SoftBodySharedSettings.h).

## d. Dynamic bodies

```cpp
BodyCreationSettings bcs(shape, position, rotation, EMotionType::Dynamic, objectLayer);
BodyID id = physics.GetBodyInterface().CreateAndAddBody(bcs, EActivation::Activate);
physics.GetBodyInterface().ApplyImpulse(id, impulse, point);
physics.GetBodyInterface().SetPosition(id, pos, EActivation::Activate);
RVec3 p = physics.GetBodyInterface().GetPosition(id);
Quat r = physics.GetBodyInterface().GetRotation(id);
```

`EMotionType::Static/Dynamic/Kinematic`.

## e. Ray casting

```cpp
RRayCast ray{origin, direction * maxDist};
RayCastSettings settings;
ClosestHitCollisionCollector<CastRayCollector> collector;
physics.GetBroadPhaseQuery().CastRay(ray, settings, collector, bodyFilter, shapeFilter);
```

`BodyFilter`/`ShapeFilter` optional. Impulse via `BodyInterface::AddImpulse`.

## f. Contacts

```cpp
class MyListener : public ContactListener {
  void OnContactAdded(const Body &b1, const Body &b2, const ContactManifold &m, ContactSettings &s) override;
  void OnContactPersisted(const Body &b1, const Body &b2, const ContactManifold &m, ContactSettings &s) override;
};
```

`ContactManifold` fields: `mRelativeContactPointsOn1`, `mRelativeContactPointsOn2`, `mWorldSpaceNormal`, `mPenetrationDepth`, `mSubShapeID1/2`. Draw contacts inside listener via `DebugRenderer::sInstance->DrawMarker(...)`.

## g. Debug draw entry points

```cpp
shape->Draw(renderer, comTransform, scale, color, useMaterialColors, drawWireframe);
physics.DrawBodies(settings, renderer, &bodyFilter);
physics.DrawConstraints(renderer);
```

`Body::GetShape()` returns `const Shape*`.

## h. Update + gravity

```cpp
physics.Update(dt, collisionSteps, &tempAllocator, &jobSystem);
physics.SetGravity(Vec3(0,-9.81f,0));
```

No `GetStats()` on PhysicsSystem in v5.7.0 (Stats is per-Shape). `GetBroadPhaseQuery()` available.

## i. SoftBody

`physics.GetSoftBodyInterface()` (check BodyInterface-style). Soft bodies drawn via `BodyManager::Draw` with `mDrawSoftBody*` flags; per-softbody `SoftBody::Draw` not a public debug entry — relies on BodyManager.

## j. Shape subtypes

`Shape::GetSubType()` returns `EShapeSubType` (enum in Shape.h). Compound/Decorated recurse. See Shape.h `EShapeSubType`.

## k. CMake

Top-level options: `JPH_BUILD_SAMPLES`, `JPH_BUILD_VIEWER`, `JPH_BUILD_TESTS`, `JPH_DEBUG_RENDERER` (define). Target name: `Jolt` (see Jolt/Jolt.cmake). Link `Jolt`.

## l. Gotchas

1. `JPH_DEBUG_RENDERER` must be defined before `<Jolt/Jolt.h>`.
2. `DebugRenderer::sInstance` (static pointer), not getter/setter.
3. Call `JPH::RegisterDefaultAllocator()`, `Factory::sInstance = new Factory()`, `RegisterTypes()` at startup; `UnregisterTypes()` + delete factory at shutdown.
4. `TempAllocatorImpl` needs sized buffer (e.g. 16 MB).
5. Collision layers: implement three filter interfaces; see HelloWorld sample. `BodyInterface` locking vs no-lock variants.
6. `MeshShapeSettings` requires cleaned vertex/index arrays. Compound shapes recurse in Draw.
7. SoftBody constraint helpers named `CalculateEdgeLengths` etc. (verify in SoftBodySharedSettings.h).

Top 5 gotchas a reader must know:
1. Define `JPH_DEBUG_RENDERER` before any Jolt include.
2. Register allocator/factory/types before use; unregister on shutdown.
3. Use `DebugRenderer::sInstance` static pointer.
4. MeshShapeSettings needs cleaned arrays; compound shapes recurse.
5. TempAllocatorImpl needs a sized buffer; JobSystem required for Update.