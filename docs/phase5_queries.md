# Phase 5 — Jolt v5.7.0 Spatial Queries, Interactive Tools, Serialization, Canonical Scene Library

**Scope:** research/spec only — no code changes.  
**Artifact:** `/home/cam/jolt_viewer/docs/phase5_queries.md` (new file; no existing file touched).  
**Jolt version:** v5.7.0, pinned `GIT_TAG v5.7.0` (`CMakeLists.txt:62`), `JPH_VERSION_MAJOR/MINOR/PATCH = 5/7/0` (`build/_deps/joltphysics-src/Jolt/Core/Core.h:8-10`). Headers measured at `build/_deps/joltphysics-src/Jolt/Physics/Collision/{RayCast,NarrowPhaseQuery,BroadPhaseQuery,ShapeCast,CollidePointResult,CastResult,BackFaceMode}.h`, `.../Collision/CollisionCollector{,Impl}.h`, `.../Physics/PhysicsSystem.h`, `.../ObjectStream/`.  
**Viewer today:** 6 scenes (`docs/scene_spec.md` §1: mixed_primitives, box_stack, compound_hull, constraints, mesh_heightfield, soft_body). Query API surface is effectively unused except a single closest-ray cast in `pv_raycast` (§1). No tools, no serialization (beyond JVSR runtime state), no glTF/JSON importer.

> Conventions follow `docs/fidelity_suite.md` and `docs/phase2_shapes.md` / `docs/phase3_constraints.md` / `docs/phase4_subsystems.md`: SI units throughout (length m, mass kg, force N, torque N·m, angle rad unless stated, velocity m/s, angular velocity rad/s, gravity −9.81 m/s²). Numbering style `P5-n` mirrors `P2-n` / `P3-n` / `P4-n` from the sibling phase docs. Gate verbs (Gate A–E) follow `docs/gates.md`: **Gate A** = zero-warning strict Debug+Release build; **Gate B** = ASan+UBSan clean headless run of every scene; **Gate C** = Lavapipe + `VK_LAYER_KHRONOS_validation`, 0 errors/0 warnings; **Gate D** = physics fidelity suite; **Gate E** = determinism state-hash stable across runs (hashes only comparable at equal `--threads`/`JV_THREADS`).

---

## 0. Inventory count

Query API surface measured in the Jolt v5.7.0 headers:

| Query family | Header | Public entry points measured |
|--------------|--------|------------------------------|
| Ray (closest + all) | `Jolt/Physics/Collision/RayCast.h` + `NarrowPhaseQuery.h` | `RayCast` (:46), `RayCastSettings` (:69), `NarrowPhaseQuery::CastRay` closest (:31) + collector (:35) |
| Shape cast (convex radius) | `Jolt/Physics/Collision/ShapeCast.h` + `NarrowPhaseQuery.h` | `ShapeCast` (:68), `RShapeCast` (:73), `ShapeCastSettings` (:91), `NarrowPhaseQuery::CastShape` (:67), `ShapeCastResult` (:116) |
| Collide point | `Jolt/Physics/Collision/NarrowPhaseQuery.h` + `CollidePointResult.h` | `NarrowPhaseQuery::CollidePoint` (:40), `CollidePointResult` (:13) |
| Collide shape | `Jolt/Physics/Collision/NarrowPhaseQuery.h` + `CollideShape.h` | `NarrowPhaseQuery::CollideShape` (:53), `CollideShapeWithInternalEdgeRemoval` (:56) |
| Broad phase (bounds / AABB body enum) | `Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h` | `BroadPhaseQuery::GetBounds` (:53), `CollideAABox` (:38), `CollideSphere` (:41), `CollidePoint` (:44), `CollideOrientedBox` (:47), `CastAABox` (:50), `CastRay` (:35) |
| Contact-pair query | `Jolt/Physics/PhysicsSystem.h` | `PhysicsSystem::WereBodiesInContact` (:251) |
| Collectors | `Jolt/Physics/Collision/CollisionCollector.h` + `CollisionCollectorImpl.h` | `CollisionCollector` base (:43), `AllHit` (:13), `ClosestHit` (:50), `ClosestHitPerBody` (:93), `AnyHit` (:178) |

**Query API catalog count: 14 catalog entries** (see §1 table).

---

## 1. Query API catalog table

Columns: **API (namespace/class::method, header:line)** | **Sync/async / threading notes** | **Viewer today (used where / absent)** | **Phase 5 slice**.

| # | API (header:line) | Sync/async & threading | Viewer today | Phase 5 slice |
|---|-------------------|------------------------|--------------|---------------|
| 1 | `JPH::NarrowPhaseQuery::CastRay(const RRayCast&, RayCastResult&, filters= {})` — closest hit (`NarrowPhaseQuery.h:31`) | Synchronous, lock-free w.r.t. broad phase; safe to call concurrently with `PhysicsSystem::Update` (queries run against a snapshot; bodies may be added/removed concurrently per `Docs/Architecture.md`). Filters: `BroadPhaseLayerFilter`, `ObjectLayerFilter`, `BodyFilter`. Treats convex as solid; returns back-face triangle hits. | **Used:** `pv_raycast` closest-hit at `src/PhysicsViewer.cpp:514` (single `RayCastResult`, normal hardcoded to `(0,1,0)` at :520 — no real surface normal, no sub-shape ID exposed). | P5-1 |
| 2 | `JPH::NarrowPhaseQuery::CastRay(const RRayCast&, const RayCastSettings&, CastRayCollector&, filters...)` — multi/any/all hits (`NarrowPhaseQuery.h:35`) | Same threading as #1. Collector-driven; early-out via `ForceEarlyOut()`. `RayCastSettings` (`RayCast.h:69`): `mBackFaceModeTriangles`/Convex (`RayCast.h:78/81`, default `IgnoreBackFaces`), `mTreatConvexAsSolid=true` (`RayCast.h:84`), `SetBackFaceMode` (`RayCast.h:75`). | **Absent** — no collector-based ray query, no any-hit / all-hit ray path, no backface-mode toggle in UI. | P5-1 |
| 3 | `JPH::NarrowPhaseQuery::CastShape(const RShapeCast&, const ShapeCastSettings&, RVec3Arg baseOffset, CastShapeCollector&, filters...)` — shape cast (`NarrowPhaseQuery.h:67`) | Synchronous; same concurrency guarantees as #1. `RShapeCast` (`ShapeCast.h:73`), `ShapeCastSettings` (`ShapeCast.h:91`): `mExtraConvexRadius=0.0f` (`ShapeCast.h:100`), `mBackFaceModeTriangles`/Convex (`:103/106`), `mUseShrunkenShapeAndConvexRadius=false` (`:109`), `mReturnDeepestPoint=false` (`:112`). `ShapeCastResult` (`ShapeCast.h:116`): `mFraction` (`:172`), `mIsBackFaceHit` (`:173`), `mContactPointOn1/2`, `mPenetrationAxis/Depth`. | **Absent** — zero hits for `CastShape`/`ShapeCast`/`ShapeCastSettings` in `src/`, `include/`, `tests/`. | P5-1 |
| 4 | `JPH::NarrowPhaseQuery::CollidePoint(RVec3Arg, CollidePointCollector&, filters...)` — point-in-shape (`NarrowPhaseQuery.h:40`) | Synchronous; all shapes treated as solid; mesh must be a closed manifold for sensible results. `CollidePointResult` (`CollidePointResult.h:13`): `mBodyID`, `mSubShapeID2`. | **Absent** — zero hits. | P5-1 |
| 5 | `JPH::NarrowPhaseQuery::CollideShape(const Shape*, Vec3Arg scale, RMat44Arg, const CollideShapeSettings&, RVec3Arg baseOffset, CollideShapeCollector&, filters...)` — overlap (`NarrowPhaseQuery.h:53`) | Synchronous. Reports penetration depth / contact points vs every overlapping shape. `baseOffset` improves float precision far from origin. | **Absent** — zero hits. | P5-1 |
| 6 | `JPH::NarrowPhaseQuery::CollideShapeWithInternalEdgeRemoval(...)` — ghost-collision-free overlap (`NarrowPhaseQuery.h:56`) | Synchronous; wraps #5 with `InternalEdgeRemovingCollector`. | **Absent** — zero hits. | P5-1 |
| 7 | `JPH::BroadPhaseQuery::GetBounds() const` — world AABox of all broadphase objects (`BroadPhaseQuery.h:53`) | Synchronous, cheap. Returns `AABox`. | **Absent** — zero hits for `GetBounds`/`BroadPhaseQuery` in `src/`. | P5-1 |
| 8 | `JPH::BroadPhaseQuery::CollideAABox(const AABox&, CollideShapeBodyCollector&, filters...)` (`BroadPhaseQuery.h:38`) | Synchronous; bounding-box only, no shape test. | **Absent** — zero hits. | P5-1 |
| 9 | `JPH::BroadPhaseQuery::CollideSphere/CollidePoint/CollideOrientedBox/CastAABox` (`BroadPhaseQuery.h:41/44/47/50`) | Synchronous; broadphase AABB-level body enumeration. | **Absent** — zero hits. | P5-1 |
| 10 | `JPH::BroadPhaseQuery::CastRay(const RayCast&, RayCastBodyCollector&, filters...)` (`BroadPhaseQuery.h:35`) | Synchronous; broadphase ray vs body AABBs only (no triangle/convex detail). | **Absent** — viewer uses narrow-phase `CastRay` instead (:514). | P5-1 |
| 11 | `JPH::PhysicsSystem::GetNarrowPhaseQuery() const` (locking) / `GetNarrowPhaseQueryNoLock() const` / `GetBroadPhaseQuery() const` (`PhysicsSystem.h:124/125/121`) | Locking query interface safe across threads; no-lock variant "use with great care" (`PhysicsSystem.h:125`). | **Used indirectly:** `pv_raycast` calls `v->system->GetNarrowPhaseQuery().CastRay(...)` (`PhysicsViewer.cpp:514`). | P5-1 (entry point already reached) |
| 12 | `JPH::PhysicsSystem::WereBodiesInContact(BodyID, BodyID) const` (`PhysicsSystem.h:251`) | Synchronous; delegates to `ContactManager::WereBodiesInContact` (`ContactListener.h:143` notes last-contact check). | **Absent** — zero hits. | P5-2 (tool: constraint welder / contact viz) |
| 13 | `JPH::CollisionCollector` base + `AllHit`/`ClosestHit`/`ClosestHitPerBody`/`AnyHit` (`CollisionCollector.h:43`; `CollisionCollectorImpl.h:13/50/93/178`) | Collector pattern; `AddHit` per hit, `OnBody`/`OnBodyEnd` hooks, `ForceEarlyOut()`, `ShouldEarlyOut()`, `UpdateEarlyOutFraction()`. | **Absent** — no custom collector implemented in viewer. | P5-1 (underlies slices) |
| 14 | `JPH::BodyInterface::AddImpulse`/`SetLinearVelocity`/`SetAngularVelocity` (tool actuators, `BodyInterface.h`) | Mutating; must run on physics thread / under `BodyLock`. Not a query but the write side tools build on. | **Used:** `pv_apply_impulse` (`PhysicsViewer.cpp:524-530`) calls `bi.AddImpulse`. | P5-2 (tools write side) |

Threading note (all queries): Jolt queries are designed to run concurrently with body add/remove and the simulation step (`build/_deps/joltphysics-src/AGENTS.md` "Architecture essentials"). The viewer's `PhysicsSystem::Update` runs on the main thread with a `JobSystemThreadPool` (`PhysicsViewer.cpp:289`); query tools issued from the ImGui/main thread must not call mutating `BodyInterface` APIs from a job. See §4 determinism.

---

## 2. Tools gap analysis

Each tool below lists: **Jolt primitives it builds on**, **input/camera hooks needed**, **determinism implications** (tools must not break FD-01 hashes unless tool actions are logged as replay events; recorder interplay with `docs/timeline_replay.md` §1 state capture).

| Tool | Jolt primitives it builds on | Input / camera hooks needed | Determinism & recorder interplay |
|------|------------------------------|-----------------------------|----------------------------------|
| Spring-damper grabber | `BodyInterface::SetLinearVelocity`/`SetAngularVelocity` (target tracking), `ActivateBodiesInAABox` (wake sleeping target under cursor), `GetCenterOfMassPosition`, `IsAdded`. Spring = `k*(target - pos) - d*vel` applied via `SetLinearVelocity` each step (app-side PD, not a Jolt constraint). | Mouse pick via existing `pv_raycast` (`PhysicsViewer.cpp:505-522`) → body ID under cursor; orbit camera (`pv_camera_orbit` :474) must release grab on right-drag; need a "grab plane" depth from ray hit point; ImGui toggle + grab strength/damping sliders. | Grab forces are external per-step velocity overrides — **nondeterministic relative to FD-01** unless every grab/release/target change is logged as a replay event and re-applied at the same logical step. Ring-buffer (`timeline_replay.md`) snapshots would need to include grab target + offset, else restore desyncs. Flag: recorder does not currently log tool actions. |
| Impulse cannon | `BodyInterface::AddImpulse(bodyID, impulse)` (already exposed via `pv_apply_impulse` :524-530), `ActivateBodiesInAABox`, `GetCenterOfMassPosition`. Shot direction from camera look vector; origin from camera pos; impulse magnitude tunable. | Fire button (e.g. right-click when not grabbing); reuse `pv_camera_orbit`/`pv_camera_fly` aim; need muzzle flash viz via `DebugRenderer::DrawLine` (:120). | Single `AddImpulse` at a known step is deterministic if step index logged; random spread/jitter must use fixed seed (scene_spec.md §8: no RNG or fixed seed 0x1234). |
| Radial explosion | `BodyInterface::AddImpulse` at explosion point scaled by `1/(dist^2)` within radius, applied to bodies found via `BroadPhaseQuery::CollideSphere` (§1 #9) or `GetBodies` + distance filter (`PhysicsViewer.cpp:537` uses `GetBodies`). `ActivateBodiesInAABox` to wake sleeping bodies in radius. | Click origin + radius slider in ImGui; optional viz sphere via `DrawTriangle` batch (`DebugRenderer.cpp:138`/`CreateTriangleBatch` :159). | Explosion impulse set must be deterministic: sort bodies by `BodyID` before applying (avoid unordered-map iteration, scene_spec.md §8). Log explosion event (origin, radius, strength, step) for replay. |
| Spawner brush | `BodyInterface::CreateBody`/`AddBody` (from `BodyCreationSettings`, `BodyCreationSettings.h:32` serializable), `PhysicsSystem::OptimizeBroadPhase` after batch spawn, `MakeBody` helper pattern (`src/Scenes.cpp:102`). Shape from primitive picker (sphere/box/capsule from §2 scene set). | Click-to-place at ray-hit point (`pv_raycast` hit position), shape/size/mass sliders, max-bodies cap guard (see §4.3 4096 cap). | Spawn changes body count → invalidates ring-buffer snapshots (timeline_replay.md: scene change clears snapshots). Spawn is **not** FD-01-safe unless logged as replay event with body config; cap change required for >4096 (§4.3). |
| Body slicer | `BodyInterface::RemoveBody`/`DestroyBody`, `GetBodies` enumeration, shape replacement (create two new bodies from `ConvexHull`/`Box` settings at slice plane, `BodyCreationSettings`). Slice = app-side geometry: split convex hull by plane (Jolt has no built-in mesh slicer; must implement half-space split of hull vertices). | Slice plane from two ray picks or screen-space line; viz cut plane via `DrawTriangle` batch. | Removing/adding bodies invalidates all snapshots; FD-01 hash breaks. Log slice op as replay event; must re-derive both halves at same step on restore. |
| Constraint welder | `TwoBodyConstraint`/fixed constraint (`FixedConstraintSettings`, `FixedConstraint.h:16` serializable), `PhysicsSystem::AddConstraint`, `WereBodiesInContact` (§1 #12) to validate pair is touching before welding, `RemoveConstraint` to unweld. | Pick two bodies (two ray casts), ImGui "Weld"/"Unweld", show weld via `DrawLine` between COM positions (`DebugRenderer.cpp:120`). | Adding/removing constraints changes island structure and solver order → FD-01 hash breaks unless logged as replay event. `WereBodiesInContact` read is deterministic at a given step. |

Common threads:
- All tools are **main-thread, per-step** and mutate the simulation → they break `docs/fidelity_suite.md` FD-01 determinism unless every tool action is serialized as a replay event and re-applied at the same logical step during restore/replay (`docs/timeline_replay.md` ring-buffer).
- The JVSR recorder (`docs/state_recorder_format.md`) saves **runtime state only**; body configuration (friction, restitution, motion quality) is **not saved** by Jolt (`state_recorder_format.md:142`). Tool-created bodies would lose their config on save/restore unless the viewer persists body config separately — a serialization gap (§3).
- `DebugRenderer` draw paths available for tool viz: `DrawLine` (:120), `DrawTriangle` (:138), `DrawText3D` (:244), `CreateTriangleBatch` (:159). All gated by `m_recordLines`/`m_recordSolids`.

---

## 3. Serialization section

### 3.1 ObjectStream coverage today

Jolt `ObjectStream` (`Jolt/ObjectStream/ObjectStream.h:17`): `EStreamType::{Text, Binary}` (:22-26), `sVersion=1`, `sRevision=0` (:35-36). Output via `ObjectStreamOut::sWriteObject` template (`ObjectStreamOut.h:29-43`) → `WriteClassData`/ `WritePointerData` (:65-66). Binary: `ObjectStreamBinaryOut` (`ObjectStreamBinaryOut.h:14`). Text: `ObjectStreamTextOut`. Reflection via `JPH_DECLARE_SERIALIZABLE_*` macros defined in `SerializableObject.h:80-142` (`NON_VIRTUAL` :80, `VIRTUAL` :109, `ABSTRACT` :119, `VIRTUAL_BASE` :131, `ABSTRACT_BASE` :142, `OUTSIDE_CLASS` :95).

Viewer-relevant types confirmed `JPH_DECLARE_SERIALIZABLE` (measured via grep of `Jolt/` headers):

| Type | Header:line | Macro |
|------|-------------|-------|
| `BodyCreationSettings` | `Jolt/Physics/Body/BodyCreationSettings.h:32` | `NON_VIRTUAL` |
| `VehicleEngineSettings` | `Jolt/Physics/Vehicle/VehicleEngine.h:22` | `NON_VIRTUAL` |
| `VehicleConstraintSettings` | `Jolt/Physics/Vehicle/VehicleConstraint.h:25` | `VIRTUAL` |
| `SphereShapeSettings` | `Jolt/Physics/Collision/Shape/SphereShape.h:14` | `VIRTUAL` |
| `BoxShapeSettings` | `.../BoxShape.h:15` | `VIRTUAL` |
| `CapsuleShapeSettings` | `.../CapsuleShape.h:14` | `VIRTUAL` |
| `TaperedCapsuleShapeSettings` | `.../TaperedCapsuleShape.h:17` | `VIRTUAL` |
| `CylinderShapeSettings` | `.../CylinderShape.h:15` | `VIRTUAL` |
| `TaperedCylinderShapeSettings` | `.../TaperedCylinderShape.h:15` | `VIRTUAL` |
| `PlaneShapeSettings` | `.../PlaneShape.h:18` | `VIRTUAL` |
| `EmptyShapeSettings` | `.../EmptyShape.h:15` | `VIRTUAL` |
| `ConvexHullShapeSettings` | `.../ConvexHullShape.h:19` | `VIRTUAL` |
| `MeshShapeSettings` | `.../MeshShape.h:24` | `VIRTUAL` |
| `HeightFieldShapeSettings` | `.../HeightFieldShape.h:44` | `VIRTUAL` |
| `CompoundShapeSettings` (abstract) | `.../CompoundShape.h:19` | `ABSTRACT` (+ `SubShapeSettings` :33 `NON_VIRTUAL`) |
| `StaticCompoundShapeSettings` | `.../StaticCompoundShape.h:19` | `VIRTUAL` |
| `MutableCompoundShapeSettings` | `.../MutableCompoundShape.h:16` | `VIRTUAL` |
| `ScaledShapeSettings` | `.../ScaledShape.h:18` | `VIRTUAL` |
| `RotatedTranslatedShapeSettings` | `.../RotatedTranslatedShape.h:17` | `VIRTUAL` |
| `OffsetCenterOfMassShapeSettings` | `.../OffsetCenterOfMassShape.h:16` | `VIRTUAL` |
| `ShapeSettings` (abstract base) | `.../Shape.h:147` | `ABSTRACT` |
| `ConvexShapeSettings` (abstract) | `.../ConvexShape.h:19` | `ABSTRACT` |
| All 12 rigid constraint settings + `PathConstraintSettings` | `Jolt/Physics/Constraints/*Constraint.h` | `VIRTUAL` (e.g. `HingeConstraintSettings` :18, `DistanceConstraintSettings` :15, `PointConstraintSettings` :15, `SwingTwistConstraintSettings` :22, `ConeConstraintSettings` :16, `SliderConstraintSettings` :18, `GearConstraintSettings` :15, `PulleyConstraintSettings` :20, `RackAndPinionConstraintSettings` :15, `FixedConstraintSettings` :16, `SixDOFConstraintSettings` :20) |
| `TwoBodyConstraintSettings` (abstract base) | `.../TwoBodyConstraint.h:17` | `ABSTRACT` |
| `SoftBodyCreationSettings` | `Jolt/Physics/SoftBody/SoftBodyCreationSettings.h:19` | `NON_VIRTUAL` |
| `SoftBodySharedSettings` (+ Vertex/Face/Edge/… nested) | `Jolt/Physics/SoftBody/SoftBodySharedSettings.h:17` | `NON_VIRTUAL` |
| `RagdollSettings` (+ Part, AdditionalConstraint) | `Jolt/Physics/Ragdoll/Ragdoll.h:23` | `NON_VIRTUAL` |
| `HairSettings` (+ SkinWeight/SkinPoint/…/Material) | `Jolt/Physics/Hair/HairSettings.h:23` | `NON_VIRTUAL` |
| `MassProperties` | `Jolt/Physics/Body/MassProperties.h:17` | `NON_VIRTUAL` |
| `LinearCurve` (+ Point) | `Jolt/Core/LinearCurve.h:18` | `NON_VIRTUAL` |
| `Color`, `AABox`, `Triangle`, `Plane` | `Jolt/ObjectStream/TypeDeclarations.h:34-39` | `OUTSIDE_CLASS` |

**Viewer today:** zero ObjectStream usage in `src/`/`include/`/`tests/` (grep for `ObjectStream` found nothing). `ENABLE_OBJECT_STREAM=ON` is Jolt's default (`CMakeLists.txt:107` note) but the viewer never calls `sWriteObject`/`sReadObject`. `CPP_RTTI_ENABLED=ON` (`CMakeLists.txt:57`) is already set (needed because `pv::DebugRenderer` subclasses `JPH::DebugRenderer`), so RTTI reflection is available.

### 3.2 JVSR single-purpose limits

From `docs/state_recorder_format.md`:
- `PhysicsSystem::SaveState` is `const` (§141); saves runtime state (transforms, velocities, sleeping flags) — **body configuration (friction, restitution, motion quality, etc.) is NOT saved** (§142: "Callers that need exact restore must persist body config separately").
- Single part per file (`SetIsLastPart(true)`), magic `"JVSR"`, header 56 bytes, SHA-256 over payload, ABI signature hash (§3.2), `jolt_version_id` = 50700 for v5.7.0 (§3.1).
- JVSR is therefore **runtime-state-only**, not a scene-file format. It cannot round-trip body/shape/material/constraint configuration — exactly what a canonical scene library needs.

### 3.3 JSON schema proposal outline (app-side)

No JSON in Jolt (grep for `json`/`JSON` in `Jolt/` tree: none — app-side schema needed). Proposed `.jvscene` JSON schema, SI units:

```
{
  "format": "jvscene",
  "version": 1,
  "jolt_version": "5.7.0",
  "units": { "length": "m", "mass": "kg", "time": "s", "gravity": [0, -9.81, 0] },
  "scene": {
    "bodies": [ { "id", "name", "motion_type": Dynamic|Kinematic|Static, "layer", "position":[x,y,z], "rotation":[x,y,z,w], "linear_velocity":[...], "angular_velocity":[...], "shape": {...}, "mass_properties": {...}, "friction", "restitution", "linear_damping", "angular_damping", "gravity_factor", "is_sensor", "contact_restitution" } ],
    "shapes": [ { "id", "type": Sphere|Box|Capsule|…, "radius", "half_extent", … } ],
    "materials": [ { "id", "friction", "restitution" } ],
    "constraints": [ { "id", "type": Hinge|Distance|…, "body_a", "body_b", "pivot_in_a", "pivot_in_b", … } ],
    "contacts": [ ]
  }
}
```
Body config stored here complements JVSR (which covers runtime state). Version field enables forward-compatible migration.

### 3.4 glTF 2.0 + KHR_physics_rigid_bodies scope

- **What exists in Jolt tree:** `JoltViewer/` is a **playback-only** app for `DebugRendererRecorder` recordings (`JoltViewer.cpp:7-43`, `Usage: JoltViewer <recording filename>`). Zero glTF / `KHR_physics` / `BinaryGLTF` importer references anywhere in the Jolt source tree (grep: 0 matches for `glTF|KHR_physics|BinaryGLTF` in viewer `src/`; only JoltViewer.cpp/h playback hits in the Jolt tree). No `KHR_physics_rigid_bodies` support.
- **What the viewer must add (app-side):** glTF 2.0 importer (JSON + `.bin` buffers, `KHR_mesh_gpu_instancing` optional), `KHR_physics_rigid_bodies` extension parsing (rigid bodies, mass, shape hints), mesh→`ConvexHullShape`/`MeshShape` conversion (convex-hull decomposition from vertex data — app-side, Jolt provides `ConvexHullShapeSettings` but no decomposer), node→`BodyCreationSettings` mapping (transform → position/rotation, mesh → shape), motor/actuator extensions (app-side, not in Jolt physics extension).
- **Export:** glTF + `KHR_physics_rigid_bodies` export of viewer scene (bodies/shapes/constraints) — entirely app-side; Jolt ObjectStream binary is the native alternative.

### 3.5 ABI / versioning rules (consistent with JVSR header approach)

Follow `docs/state_recorder_format.md` §3.1-3.2 pattern: fixed header with magic, `format_version`, `header_size`, `jolt_version_id`, `abi_signature_hash`, `payload_length`, SHA-256 over payload. Any new member added to a serializable settings class must update both `SaveBinaryState`/`RestoreBinaryState` paths (Jolt convention, AGENTS.md "Settings vs. runtime objects") and the JSON schema version must bump. ObjectStream `sVersion=1`/`sRevision=0` (`ObjectStream.h:35-36`) is the model.

---

## 4. Canonical scene library mapping

The 10 Phase 5 scenes from the roadmap spec, mapped to existing viewer scenes and Phase 2/3/4 dependencies:

| # | Phase 5 scene (roadmap) | Existing viewer scene overlap | Phase 2/3/4 deps | Stress / perf notes |
|---|-------------------------|-------------------------------|------------------|---------------------|
| 1 | Fidelity suite rigs | `mixed_primitives` (all primitives on ground) | Phase 2 shapes (all 16), soft body | Baseline fidelity harness (`docs/fidelity_suite.md`); low body count |
| 2 | Tower | `box_stack` (55-box pyramid) | Phase 2 box shape, contact stability | Contact-solver stress; high island count |
| 3 | Cradle / pendulum | `constraints` (5 spheres chained by distance + hinge) | Phase 3 distance/hinge constraints | Long-chain constraint solver; energy drift check |
| 4 | CCD range | — (new) | Phase 2 shapes (sphere/box), fast-moving bodies | Continuous collision detection for tunneling; thin objects |
| 5 | 10k avalanche | — (new; exceeds cap) | Phase 2 box/sphere, sleeping islands | **10k dynamic bodies** — current `PhysicsSystem::Init(4096, 0, 16384, 8192, ...)` caps at **4096 bodies** (`src/PhysicsViewer.cpp:272`). Cap change + broadphase tuning required before this scene can load. |
| 6 | Constraint showcase | `constraints` (subset) | Phase 3 all 12 constraint types + vehicle | Constraint matrix; `DrawConstraint`/`DrawConstraintLimits` viz |
| 7 | Ragdoll arena | `soft_body` (single cloth) — partial | Phase 4 soft body / RagdollSettings (`Ragdoll.h:23`) | Multiple ragdolls, self-collision, contact listener viz |
| 8 | Vehicle proving ground | — (new) | Phase 4 vehicles (`VehicleConstraint.h:23`, `VehicleEngineSettings` :22 serializable) | Suspension, tire friction curves, engine round-trip |
| 9 | Soft-body / hair lab | `soft_body` (cloth 16×16) | Phase 4 soft body (`SoftBodySharedSettings.h:17`), Compute (hair, `JPH_USE_VK` OFF `CMakeLists.txt:54`) | Cloth pressure, rods, tets; hair needs compute — dxc stub (`docs/phase4_subsystems.md §2.3`), build-risk isolation |
| 10 | Character course | — (new) | Phase 4 characters (`Character.h:16`, `CharacterVirtual.h:23`) | Stairs, floor-stick, slope, push bodies, moving platforms |

### 4.1 Body-cap verification (10k avalanche blocker)

`src/PhysicsViewer.cpp:270-272`:
```cpp
static PVViewer* initSystem(PVViewer* v, float gravity) {
    v->system.reset(new JPH::PhysicsSystem());
    v->system->Init(4096, 0, 16384, 8192, v->bpli, v->ovbpf, v->ovpf);
```
`PhysicsSystem::Init(maxBodies, maxBodyPairs, maxContactConstraints, maxBodiesInBroadPhasePhasePairs?, ...)` — first arg `4096` is the max-bodies cap. **The 10k avalanche scene cannot be loaded until this cap is raised** (and `TempAllocatorImpl(64*1024*1024)` at :285, job system at :289 reviewed for the larger count). Flag: cap change needed; re-verify `Init` signature against `PhysicsSystem.h` before editing (no code change in this spec).

### 4.2 Viewer today vs Phase 5 scenes

Existing 6 scenes cover fidelity rigs (mixed_primitives), tower (box_stack), cradle/pendulum (constraints subset), soft-body lab (soft_body). Missing: CCD range, 10k avalanche (cap-blocked), constraint showcase (full matrix), ragdoll arena, vehicle proving ground, character course.

---

## 5. Proposed ordered slices P5-1..P5-n

Atomic, Gate A/B/C/D-verifiable. Order: queries sandbox core → tools → serialization → canonical scenes grouped by dependency. Each slice: files owned, verification commands, dependencies.

| Slice | Title | Files owned | Verification commands | Dependencies |
|-------|-------|-------------|----------------------|--------------|
| P5-1 | Query API sandbox core (headless-verifiable) | `src/PhysicsViewer.cpp` (query command surface), `src/Scenes.cpp` (query test scene), `include/PhysicsViewer/Scenes.h` | Strict Debug+Release build (Gate A); headless CLI query commands (`--raycast`, `--shapecast`, `--collidepoint`, `--collideshape`, `--broadphase`) run via Lavapipe headless (Gate C); hash-twice at pinned `--threads` (Gate E); ASan clean (Gate B) | Jolt headers measured (§1); existing `pv_raycast` (:514) as template |
| P5-2 | Query viz + contact-pair tools | `src/DebugRenderer.cpp` (query hit lines/triangles/labels), `src/ImGuiOverlay.cpp` (query panel) | Gate A + Gate C; visual check of hit normals / contact points via `DrawLine` :120 / `DrawTriangle` :138 / `DrawText3D` :244 | P5-1 |
| P5-3 | Interactive tools: grabber + impulse cannon | `src/PhysicsViewer.cpp` (tool step hooks), `src/ImGuiOverlay.cpp` (tool sliders) | Gate A/B; grab/release determinism: log tool actions as replay events, verify restore matches (Gate E interplay with `timeline_replay.md`) | P5-1, P5-2 |
| P5-4 | Interactive tools: radial explosion + spawner brush | `src/PhysicsViewer.cpp` | Gate B (spawner must respect 4096 cap until cap raised); spawner spawn determinism (fixed-seed placement, sorted BodyID application) | P5-3; cap change for >4096 |
| P5-5 | Interactive tools: body slicer + constraint welder | `src/PhysicsViewer.cpp` | Gate A/B; slicer hull split correctness; welder uses `WereBodiesInContact` precondition | P5-3 |
| P5-6 | Serialization: ObjectStream coverage audit + JVSR limit wrap | `docs/` (no code); app-side JSON schema draft | Gate A (no code); review that all viewer-relevant settings types (§3.1 table) are `JPH_DECLARE_SERIALIZABLE` | — |
| P5-7 | Serialization: app-side `.jvscene` JSON schema + read/write | `src/` (new JSON scene loader/writer) | Gate A; round-trip a canonical scene, compare body configs (friction/restitution) — JVSR does not cover these (§3.2) | P5-6 |
| P5-8 | Serialization: glTF 2.0 + KHR_physics import/export scope | `src/` (new glTF importer) | Gate A; import a glTF with rigid bodies → bodies/shapes; note dxc/HLSL not needed (CPU-only import) | P5-7; mesh→convex-hull converter app-side |
| P5-9 | Canonical scenes: fidelity rigs + tower + cradle/pendulum (overlap existing) | `src/Scenes.cpp` | Gate D fidelity suite on these 3; Gate E hash stability | P5-1..P5-5 |
| P5-10 | Canonical scenes: CCD range + constraint showcase | `src/Scenes.cpp` | Gate D; CCD tunneling cases; full constraint matrix viz | P5-9 |
| P5-11 | Canonical scenes: ragdoll arena + vehicle proving ground | `src/Scenes.cpp` | Gate D; vehicle engine `mInertia`/`mAngularDamping` round-trip (FD-12-style touchpoint) | P5-10, Phase 4 vehicle/soft-body |
| P5-12 | Canonical scenes: soft-body/hair lab + character course | `src/Scenes.cpp` | Gate D; hair compute blocked by dxc stub — isolate as build-risk (`docs/phase4_subsystems.md §2.3`) | P5-11, Phase 4 compute (dxc) |

**Verified body-cap fact:** 10k avalanche (P5 scene 5) is blocked by `Init(4096, ...)` at `src/PhysicsViewer.cpp:272`; cap change + perf budget measurement plan (`--benchmark`) required before P5-9/10 can include it.

---

## 6. Open questions

1. **Headless query CLI surface vs ImGui-only tools:** Should query commands (`--raycast`, `--shapecast`, …) be exposed through the headless CLI (`docs/headless_cli.md`) so P5-1 is verifiable without a GUI, or are tools ImGui-only? This affects whether `pv_raycast`-style C API entries suffice or a new headless command dispatcher is needed.
2. **Replay determinism for tool actions:** Tools mutate per-step. Must every tool action (grab target/offset, impulse, explosion, spawn, slice, weld) be logged as a replay event and re-applied at the same logical step to preserve FD-01 hashes? How does this integrate with `docs/timeline_replay.md` ring-buffer snapshots (which are invalidated by body-count changes — spawner/slicer)?
3. **glTF physics extension coverage gaps:** `KHR_physics_rigid_bodies` support level (primitive shapes only? compound? constraints? motors) must be defined; Jolt provides no glTF importer and no `KHR_physics` support — all app-side. Mesh→convex-hull decomposition algorithm (VHACD? app-side simple hull?) TBD.
4. **10k-body perf budget measurement plan:** `--benchmark` exists; need a pinned `JV_THREADS`, frame-time budget, and hash baseline for the 10k avalanche after the `Init(4096,…)` cap is raised. Define pass/fail thresholds (ms/frame, island split, solver iterations) before P5 scene 5 is marked complete.
5. **ObjectStream vs JSON vs JVSR division of labor:** Confirm the viewer will use ObjectStream binary for runtime state (JVSR), JSON for scene config/body metadata, and glTF for interchange — and that no single format is expected to do all three (body config not saved by Jolt §3.2).
6. **Serialization gate for tool-created bodies:** Spawner/slicer create bodies at runtime; JVSR won't persist their `BodyCreationSettings` config (§3.2). Must the viewer maintain a parallel body-config registry for save/restore?

---

**Status of this artifact:** spec only. No source files modified. `docs/phase5_queries.md` created at `/home/cam/jolt_viewer/docs/phase5_queries.md`.
