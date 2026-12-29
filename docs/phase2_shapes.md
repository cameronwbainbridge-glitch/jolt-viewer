# Phase 2 — Jolt v5.7.0 Shape / Body / Material Matrix Gap Analysis

**Scope:** research/spec only — no code changes.  
**Artifact:** `/home/cam/jolt_viewer/docs/phase2_shapes.md` (new file; no existing file touched).  
**Jolt version:** v5.7.0, headers at `build/_deps/joltphysics-src/Jolt/Physics/Collision/Shape/`.  
**Viewer scenes (6):** MixedPrimitives, BoxStack, CompoundHull, Constraints, MeshHeightfield, SoftBody (`src/Scenes.cpp`, `src/PhysicsViewer.cpp`).

> Conventions follow `docs/fidelity_suite.md`: SI units throughout (length m, mass kg, density kg/m³, velocity m/s, acceleration m/s², gravity −9.81 m/s²). Shape/Settings pairs are Jolt's standard pattern: `*Settings` is serializable / authorable; `Create()` yields the runtime `Shape`.

---

## 0. Shape inventory count

Headers found in `Jolt/Physics/Collision/Shape/*Shape.h`: **22 files** total.

| Kind | Headers | Count |
|------|---------|-------|
| Base classes (abstract) | `Shape.h`, `ConvexShape.h`, `CompoundShape.h`, `DecoratedShape.h` | 4 |
| Concrete shapes (in scope per brief) | Sphere, Box, Capsule, TaperedCapsule, Cylinder, TaperedCylinder, Plane, Empty, ConvexHull, Mesh, HeightField, StaticCompound, MutableCompound, Scaled, RotatedTranslated, OffsetCenterOfMass | **16** |
| Concrete shape (present in headers, NOT in brief's list) | `TriangleShape.h` | 1 |
| Non-shape headers in dir | `CompoundShapeVisitors.h`, `GetTrianglesContext.h`, `ScaleHelpers.h`, `SubShapeID.h`, `SubShapeIDPair.h` | 5 |

**The catalog below covers the 16 in-scope concrete shapes + CompoundShape base + DecoratedShape base.** `TriangleShape` and `EShapeSubType::Triangle` exist in v5.7.0 (convex, sub-shape of mesh triangles) but are not part of the viewer's scene set and are not in the Phase 2 brief list; noted as out-of-scope.

`EShapeType` groups (from `Shape.h` §55-72): Convex, Compound, Decorated, Mesh, HeightField, SoftBody, User1-4, Plane, Empty.  
`EShapeSubType` full enum (`Shape.h` §75-124) lists 33 entries; the 16 concrete in-scope types map one-to-one to `EShapeSubType` entries Sphere..Empty.

Every concrete shape has a matching `*Settings` class deriving from `ShapeSettings` (or `ConvexShapeSettings`/`CompoundShapeSettings`/`DecoratedShapeSettings`), each with `Create() -> ShapeResult` and serializable via `SaveBinaryState`/`RestoreBinaryState`.

---

## 1. Shape catalog table

| # | Shape (header) | Settings class | Viewer today (scene / mechanism) | DebugRenderer support today | Phase 2 slice |
|---|----------------|----------------|----------------------------------|-----------------------------|---------------|
| 1 | `SphereShape` (`SphereShape.h`) | `SphereShapeSettings` (radius) | **Used:** MixedPrimitives dynamic sphere (0.5 m), Constraints spheres (0.2 m), MixedPrimitives small sphere (0.2 m) | Drawn — `shape->Draw()` in `PhysicsViewer.cpp` (generic dispatch; sphere has its own `Draw`) | P2-1 (primitive completeness baseline — already present) |
| 2 | `BoxShape` (`BoxShape.h`) | `BoxShapeSettings` (halfExtent, convexRadius) | **Used:** every scene ground + stacks; `MakeBody` helper; `PhysicsViewer.cpp` ground detection keys on `GetSubType()==Box && Static` | Drawn (ground gray / palette) | P2-1 (baseline — present) |
| 3 | `CapsuleShape` (`CapsuleShape.h`) | `CapsuleShapeSettings` (halfHeightOfCylinder, radius; sphere when halfHeight==0) | **Used:** MixedPrimitives (0.3 r, 0.5 hh; `src/Scenes.cpp:144` `CapsuleShapeSettings(0.5f,0.3f)` — first arg is halfHeight) | Drawn (generic `Draw`) | P2-1 (present) |
| 4 | `TaperedCapsuleShape` (`TaperedCapsuleShape.h`) | `TaperedCapsuleShapeSettings` (halfHeight, topRadius, bottomRadius; may degenerate to Sphere/RotatedTranslated) | **Used:** MixedPrimitives (0.5 hh, 0.4 top, 0.2 bottom) | Drawn — has `mGeometry` cache + custom `Draw` | P2-1 (present — verify draw path) |
| 5 | `CylinderShape` (`CylinderShape.h`) | `CylinderShapeSettings` (halfHeight, radius, convexRadius) | **Used:** MixedPrimitives (0.5 hh, 0.4 r; `src/Scenes.cpp:146` `CylinderShapeSettings(0.5f, 0.4f)`) | Drawn (generic `Draw`) | P2-1 (present — verify draw path) |
| 6 | `TaperedCylinderShape` (`TaperedCylinderShape.h`) | `TaperedCylinderShapeSettings` (halfHeight, topRadius, bottomRadius, convexRadius; degenerates to Cylinder when radii equal) | **ABSENT** — not instantiated in any scene | Untested — class declares `Draw` but viewer never constructs one | P2-2 |
| 7 | `PlaneShape` (`PlaneShape.h`) | `PlaneShapeSettings` (plane, material, halfExtent; default 1000 m; static/kinematic only, `MustBeStatic()==true`) | **ABSENT** — not instantiated | Untested — declares `Draw`; infinite plane rendering is an open question (projected grid vs finite disc) | P2-3 |
| 8 | `EmptyShape` (`EmptyShape.h`) | `EmptyShapeSettings` (centerOfMass; no volume, collides with nothing) | **ABSENT** | Untested — `Draw` is a no-op; sensor/trigger use case | P2-3 |
| 9 | `ConvexHullShape` (`ConvexHullShape.h`) | `ConvexHullShapeSettings` (points array, maxConvexRadius, maxErrorConvexRadius, hullTolerance; cMaxPointsInHull=256) | **Used:** MixedPrimitives (8-point cube), CompoundHull (tetrahedra) | Drawn — has `mGeometry` cache + `DrawShrunkShape` debug helper | P2-4 |
| 10 | `MeshShape` (`MeshShape.h`) | `MeshShapeSettings` (vertices/indexed triangles, materials, maxTrianglesPerLeaf=8, activeEdgeCosThresholdAngle, perTriangleUserData, buildQuality) | **Used:** MeshHeightfield scene (2 cubes, static) | Drawn — has `mGeometry`, `sDrawTriangleGroups`/`sDrawTriangleOutlines` toggles; backface modes live in `RayCastSettings`/`CollideShapeSettings`, not the renderer | P2-5 |
| 11 | `HeightFieldShape` (`HeightFieldShape.h`) | `HeightFieldShapeSettings` (samples, offset, scale, sampleCount, blockSize=2, bitsPerSample=8..16, materialIndices, materials; cNoCollisionValue=FLT_MAX holes) | **Used:** MixedPrimitives (4×4, 8-bit default), MeshHeightfield (32×32, 8-bit default) | Drawn — `mGeometry` array, `sDrawTriangleOutlines`; >8-bit / sub-shape lookup paths untested by viewer | P2-6 |
| 12 | `StaticCompoundShape` (`StaticCompoundShape.h`) | `StaticCompoundShapeSettings` (inherits `CompoundShapeSettings::AddShape`; single-subshape degenerates to RotatedTranslated/child) | **Used:** MixedPrimitives, CompoundHull (2-subshape compounds) | Drawn via compound `Draw` (walk sub-shapes) | P2-7 |
| 13 | `MutableCompoundShape` (`MutableCompoundShape.h`) | `MutableCompoundShapeSettings` (inherits `CompoundShapeSettings`) | **ABSENT** | Untested — compound `Draw` path exists; live-edit `ModifyShapes`/`AddShape`/`RemoveShape` need `BodyInterface::NotifyShapeChanged` + Vulkan instance sync | P2-8 |
| 14 | `ScaledShape` (`ScaledShape.h`) | `ScaledShapeSettings` (inner shape + scale vec3; non-uniform / negative allowed) | **ABSENT** | Untested — decorator `Draw` mirrors child geometry under the model matrix; invalid-scale handling (`IsValidScale`/`MakeScaleValid`) needs test | P2-9 |
| 15 | `RotatedTranslatedShape` (`RotatedTranslatedShape.h`) | `RotatedTranslatedShapeSettings` (position, rotation, inner shape) | **Used:** MixedPrimitives (box at origin, identity) | Drawn via decorator `Draw` | P2-7 (with compounds) |
| 16 | `OffsetCenterOfMassShape` (`OffsetCenterOfMassShape.h`) | `OffsetCenterOfMassShapeSettings` (offset, inner shape; shifts COM) | **ABSENT** | Untested — decorator `Draw`; COM offset changes mass properties / inertia | P2-9 |

**Bases (for reference, not instantiated directly):**
- `Shape` (`Shape.h`) — abstract root; `EShapeType`/`EShapeSubType` enums, `GetUserData`, `Draw`, `GetTrianglesStart/Next`, `GetStats`, `GetVolume`, `IsValidScale`.
- `ConvexShape` (`ConvexShape.h`) — abstract; `mMaterial`, `mDensity` (kg/m³), `GetSupportFunction`, `ESupportMode`.
- `CompoundShape` (`CompoundShape.h`) — abstract; `SubShapes` array, `GetSubShapes`, `GetCompoundUserData`, `IsValidScale` shear rules.
- `DecoratedShape` (`DecoratedShape.h`) — abstract; `mInnerShape`, forwards most virtuals to inner shape.

**Viewer usage summary:** 10 of 16 in-scope concrete shapes are instantiated today (Sphere, Box, Capsule, TaperedCapsule, Cylinder, ConvexHull, RotatedTranslated, StaticCompound, HeightField, Mesh). **6 are ABSENT:** TaperedCylinder, Plane, Empty, MutableCompound, Scaled, OffsetCenterOfMass.

---

## 2. Body / material matrix

`BodyCreationSettings` fields (`Jolt/Physics/Body/BodyCreationSettings.h`) mapped to the viewer's usage (`src/Scenes.cpp` `MakeBody` helper at line 102; `PhysicsViewer.cpp` `BPLI`/`OVPF`/`OVBPF`/`CL` at lines 117-151).

| Feature | Jolt v5.7.0 field (SI where noted) | Viewer today | Gap | Phase |
|---------|-----------------------------------|--------------|-----|-------|
| Motion type | `mMotionType` (`EMotionType`: Static/Dynamic/Kinematic) | Static ground + dynamic movers; no kinematic bodies | Kinematic not exercised | P2-10 |
| Allowed DOFs | `mAllowedDOFs` (`EAllowedDOFs`: All, etc.; 2D restriction) | `All` everywhere | 2D/constrained-DOF not exercised | P2-10 |
| Sensor / trigger | `mIsSensor` (collision callbacks, no response) | `false` everywhere | Sensor bodies not exercised | P2-3 (with Empty/Plane) |
| Friction | `mFriction` (dimensionless, 0..1 typical; combine via `PhysicsSystem::SetCombineFriction`) | Default 0.2, never set per-body | Per-body friction matrix not covered | P2-10 |
| Restitution | `mRestitution` (dimensionless, 0..1 typical; combine via `PhysicsSystem::SetCombineRestitution`) | Default 0.0, never set per-body | Restitution matrix not covered | P2-10 |
| Linear damping | `mLinearDamping` (1/s; `dv/dt = -c·v`) | Default 0.05 | Not varied | P2-10 |
| Angular damping | `mAngularDamping` (1/s) | Default 0.05 | Not varied | P2-10 |
| Max linear velocity | `mMaxLinearVelocity` (m/s) | Default 500 | Not varied | P2-10 |
| Max angular velocity | `mMaxAngularVelocity` (rad/s) | Default 0.25·π·60 | Not varied | P2-10 |
| Gravity factor | `mGravityFactor` (×g; viewer gravity −9.81 m/s²) | Default 1.0 | Not varied | P2-10 |
| Mass override | `mOverrideMassProperties` + `mMassPropertiesOverride` / `mInertiaMultiplier` | Default calculate-from-shape | Mass/inertia override not covered | P2-10 |
| Motion quality / CCD | `mMotionQuality` (`EMotionQuality`: Discrete/Custom/...; `mEnhancedInternalEdgeRemoval`) | Default `Discrete` | CCD/tunnelling (FD-11) not covered by viewer scenes | P2-10 / Gate D |
| Layer | `mObjectLayer` (`ObjectLayer`, width = JPH_OBJECT_LAYER_BITS) | Layers 0 (NON_MOVING) / 1 (MOVING) only | Full layer matrix not covered | P2-11 |
| Collision group | `mCollisionGroup` (`CollisionGroup`) | Default (group 0, all mask bits) | Group filtering not covered | P2-11 |
| User data | `mUserData` (uint64) | Not set | Per-body user data not covered | P2-10 |
| Shape | `mShape`/`mShapePtr` (`ShapeSettings`/`Shape`) | 10 shapes (see §1) | 6 shapes absent | P2-1..P2-9 |
| Position / rotation / velocity | `mPosition`, `mRotation`, `mLinearVelocity`, `mAngularVelocity` (m/s, rad/s) | Set via `MakeBody`; velocities zero | Initial-velocity rigs not covered | P2-10 |
| Material (per-shape) | `PhysicsMaterial` (friction/restitution) on `ConvexShapeSettings.mMaterial` / mesh per-triangle | Default material everywhere | Per-shape / per-triangle material not covered | P2-10 |
| Surface velocity (conveyor) | `ContactSettings.mRelativeLinearSurfaceVelocity` / `mRelativeAngularSurfaceVelocity` (`ContactListener.h`); set in `ContactListener::OnContactAdded` | Contact listener counts contacts only; no surface velocity injected | Conveyor-belt / rotating-drum surface-velocity behaviour (FD-05) not covered | P2-10 |

**Materials note:** `PhysicsMaterial` is referenced by shape settings (`ConvexShapeSettings.mMaterial`, `MeshShapeSettings.mMaterials`, `HeightFieldShapeSettings.mMaterials`). The viewer never passes a non-default material, so all bodies use `PhysicsMaterial::sDefault`. Per-shape-material and per-triangle-user-data (`MeshShapeSettings.mPerTriangleUserData`, `MeshShape::GetTriangleUserData`) are Phase 2 gaps.

---

## 3. Collision-layer analysis

### 3.1 Current setup (measured)

`JPH_OBJECT_LAYER_BITS` default is **16** (`Jolt/Core/Core.h` §18-19); `ObjectLayer` = `uint16` (`ObjectLayer.h` §12-13). The viewer's `PhysicsViewer.cpp` hardcodes a **2-layer** configuration (lines 117-137):

- `BPLI` (`BroadPhaseLayerInterface`): `m[2]`, `GetNumBroadPhaseLayers() == 2`, maps ObjectLayer 0→BPL 0, 1→BPL 1.
- `OVPF` (`ObjectLayerPairFilter`): collide 0↔1 and 1↔1; 0↔0 does NOT collide (ground-vs-ground filtered out).
- `OVBPF` (`ObjectVsBroadPhaseLayerFilter`): layer 0 collides only with BPL 1; layer 1 collides with everything.
- Scene layers: `LAYER_NON_MOVING = 0`, `LAYER_MOVING = 1` (`Scenes.cpp` lines 70-71).

The ABI descriptor string (`PhysicsViewer.cpp` line 1067) records `OLB=<JPH_OBJECT_LAYER_BITS>` so state-recorder blobs are ABI-lockstep (`docs/state_recorder_format.md` §3.2 flags `OLB, DP, DR, PE, OS, TS, CPD`).

### 3.2 Campaign to 16 / 32 / 64-bit `OBJECT_LAYER_BITS`

`JPH_OBJECT_LAYER_BITS` is a **compile-time** macro set by Jolt's CMake (`Jolt/Jolt.cmake` §874-875: `target_compile_definitions(Jolt PUBLIC JPH_OBJECT_LAYER_BITS=${OBJECT_LAYER_BITS})`). It defaults to 16 in `Jolt/Core/Core.h` and is consumed by `ObjectLayer.h` (`uint16`/`uint32`/`uint64` typedef). Changing it is **not** a viewer source edit — it is a CMake PUBLIC propagation + rebuild of Jolt and the viewer (same ABI hash input `OLB=...`).

| Target bits | `ObjectLayer` type | Max layers | What must be reworked in viewer | Risk |
|-------------|-------------------|------------|----------------------------------|------|
| 16 (current) | `uint16` | 65535 (2 used) | None — baseline | None |
| 32 | `uint32` | ~4.3e9 | `BPLI.m[2]` array sized for 2 layers still works (indexed by layer value, but layers >1 need entries); `OVPF`/`OVBPF` logic hardcodes `a==0`/`a==1` — must become table-driven; `GetBroadPhaseLayerName` returns `"L"` — fine | Medium: hardcoded layer literals in `OVPF`/`OVBPF` |
| 64 | `uint64` | huge | Same as 32; BPL count (currently 2) may need to scale if more layers added; `BroadPhaseLayer::Type` width follows | Medium: same + any code casting `BroadPhaseLayer` to narrow int |

**Slices:**
- **P2-11a:** Keep 16-bit baseline; make `BPLI`/`OVPF`/`OVBPF` table-driven (no literal `0`/`1` assumptions) so layer count is data, not code. Files: `src/PhysicsViewer.cpp`. Verification: Gate A strict build, all 6 scenes headless.
- **P2-11b:** Switch Jolt build to `OBJECT_LAYER_BITS=32` via CMake (public propagation `JPH_OBJECT_LAYER_BITS=${OBJECT_LAYER_BITS}`); confirm ABI descriptor string changes `OLB=16→OLB=32`; all scenes still pass. Files: `CMakeLists.txt` (Jolt cache var), `src/PhysicsViewer.cpp` (table-driven filters). Verification: Gate A + Gate B (ASan) + ABI descriptor match.
- **P2-11c:** Switch to `OBJECT_LAYER_BITS=64`; same verification. Depends on P2-11b.

**Risks:** `BroadPhaseLayer` is a separate type from `ObjectLayer`; viewer's BPLI maps 1:1 today but nothing enforces it at higher bit widths. `ObjectLayerPairFilter`/`ObjectVsBroadPhaseLayerFilter` receive the widened type; hardcoded comparisons must be reviewed. State-recorder `OLB` flag means 16↔32↔64 blobs are intentionally incompatible (FD-13E) — document as a breaking ABI change.

---

## 4. DebugRenderer gaps per shape

Measured against `src/DebugRenderer.cpp` (full read) and `src/PhysicsViewer.cpp` draw call site (lines 714-731: `shape->Draw(v->debugRenderer.get(), t, scale, c, false, wireframe)`).

The viewer's draw path is **generic**: every body calls `Shape::Draw()` which dispatches to the concrete shape's override. `DebugRenderer.cpp` implements `DrawLine`, `DrawTriangle`, `CreateTriangleBatch` (x2), `DrawGeometry`, `DrawText3D` (no-op). `DrawGeometry` reads `geom->mLODs[0].mTriangleBatch`, casts to `BatchImpl`, transforms vertices by `inModelMatrix`, and emits triangles to `solid`. It ignores `inWorldSpaceBounds`, `inLODScaleSq`, `inCullMode`, `inCastShadow`, `inDrawMode != Solid` (early return).

| Shape | DebugRenderer today | Gap | Required for Phase 2 |
|-------|--------------------|-----|----------------------|
| Sphere / Box / Capsule / Cylinder / TaperedCapsule / ConvexHull | Drawn via concrete `Draw` → `DrawTriangle`/`DrawLine` (primitives have Jolt-implemented tessellation) | None for convex primitives | None |
| TaperedCylinder | Untested (never instantiated) | `Draw` exists in Jolt; viewer path unexercised | Instantiate in a scene; confirm `DrawGeometry` receives a valid batch |
| Plane | Untested | Infinite plane; `Draw` renders within `mHalfExtent` (default 1000 m) — rendering a 2000 m quad each frame is wasteful; open question: projected grid vs finite disc | Decide representation; possibly custom grid drawing in `DrawGeometry` or viewer-side |
| Empty | Untested | `Draw` is a no-op (nothing to draw) — acceptable for a trigger volume | None (no-op is correct) |
| Mesh / HeightField | Drawn via `DrawGeometry` with cached `mGeometry` (per-shape `DebugRenderer::GeometryRef`) | Mesh: backface modes (`ECullMode`) ignored by `DrawGeometry` (cullMode param discarded); HeightField >8-bit and sub-shape lookup untested | Honor `inCullMode` in `DrawGeometry`; test 16-bit `mBitsPerSample` and `GetSubShapeCoordinates`/`ProjectOntoSurface` |
| StaticCompound / RotatedTranslated | Drawn via compound/decorator `Draw` walking children | None beyond child-shape coverage | Cover Scaled/OffsetCenterOfMass decorator children |
| MutableCompound | Untested | Same draw path as StaticCompound; live edits need `NotifyShapeChanged` + Vulkan instance-buffer sync (instance data is per-body transform, not per-shape geometry) | P2-8: verify instance sync after `ModifyShapes` |
| Scaled / OffsetCenterOfMass | Untested | `DrawGeometry` applies `inModelMatrix` from body transform; nested decorator scale/COM offset is handled inside Jolt's `Draw` → local bounds transform. Need to confirm non-uniform/negative scale draws correctly | Test `IsValidScale`/`MakeScaleValid` edge cases; verify mirrored (negative scale) rendering |

**Key `DrawGeometry` limitation:** it always uses `geom->mLODs[0]` and `EDrawMode::Solid` only; `ECullMode` is accepted but ignored (backface culling not applied). For Mesh/HeightField wireframe + backface-mode visualization this is a Phase 2 gap (P2-5/P2-6).

---

## 5. Proposed ordered slices P2-1 … P2-11

Each slice is atomic, touches only the files listed, and is verifiable via Gate A (strict build) + Gate B (ASan headless all scenes) + a scene-specific smoke/hash check. "Existing scenes + new scene additions" means slices add new bodies/shapes to existing scenes (preferred, keeps scene count at 6) or add new scene IDs only where the brief requires a distinct mechanism (Plane/Empty sensor, MutableCompound live-edit).

> Gate verbs: **Gate A** = `cmake -DCMAKE_BUILD_TYPE=Debug && cmake --build . -j` and Release, 0 warnings/errors (`-Wall -Wextra -Wpedantic` + `PV_STRICT_FLAGS` incl. `-Werror`). **Gate B** = ASan+UBSan build, run all 6 scenes headless `--headless --frames 120`, 0 sanitizer reports. **Gate C** = Lavapipe + `VK_LAYER_KHRONOS_validation`, 0 errors/warnings. **Gate D** = fidelity suite FD-11 touchpoints (CCD anti-tunnelling) where relevant. **Gate E** = determinism state-hash stable across runs (ABI `OLB` flag must be stable within a slice).

### P2-1 — Primitive baseline (already present; lock & verify)
- **Goal:** Confirm Sphere/Box/Capsule/TaperedCapsule/Cylinder in MixedPrimitives are stable under Gates A/B/C/E; add per-body friction/restitution overrides to the matrix doc (no code).
- **Files owned:** `docs/phase2_shapes.md` only (spec); no source change. If verification reveals an issue, file a follow-up ticket.
- **Verification:** Gate A Debug+Release; Gate B headless all scenes 120 frames; Gate C Lavapipe; Gate E state hash across 3 runs.
- **Dependencies:** none.

### P2-2 — TaperedCylinder + Plane + Empty (new primitive bodies)
- **Goal:** Instantiate TaperedCylinder, Plane, Empty in MixedPrimitives (or a dedicated new scene) so all convex + "other" primitives are covered.
- **Files owned:** `src/Scenes.cpp` (add bodies), `include/PhysicsViewer/Scenes.h` (no change if reusing MixedPrimitives; new SceneId only if a dedicated scene is added).
- **Verification:** Gate A; Gate B; Gate D not applicable; Gate E hash (new bodies change hash — re-baseline).
- **Dependencies:** P2-1.

### P2-3 — Plane rendering decision + Empty sensor use
- **Goal:** Decide Plane infinite-vs-disc rendering (projected grid vs finite disc); document Empty sensor/trigger usage with `mIsSensor=true` and a non-colliding layer.
- **Files owned:** `docs/phase2_shapes.md` (decision record); `src/DebugRenderer.cpp` only if custom grid drawing is adopted (deferred — open question).
- **Verification:** design review; no build impact unless grid drawing adopted.
- **Dependencies:** P2-2.

### P2-4 — ConvexHull variants + RotatedTranslated completeness
- **Goal:** Add more ConvexHull point counts (near cMaxPointsInHull=256) and varied RotatedTranslated transforms; confirm `DrawShrunkShape` debug helper can be enabled.
- **Files owned:** `src/Scenes.cpp`.
- **Verification:** Gate A; Gate B; Gate E re-baseline.
- **Dependencies:** P2-1.

### P2-5 — Mesh backface modes + per-triangle user data
- **Goal:** Exercise `MeshShapeSettings.mPerTriangleUserData=true`, `MeshShape::GetTriangleUserData`, and backface modes (`RayCastSettings::mBackFaceMode`/`CollideShapeSettings::mBackFaceMode`) via raycasts against the MeshHeightfield scene; `DebugRenderer.DrawGeometry` cullMode handling.
- **Files owned:** `src/Scenes.cpp` (mesh build + raycast probe), `src/PhysicsViewer.cpp` (raycast path already exists at `pv_raycast`).
- **Verification:** Gate A; Gate B; Gate D FD-11 not applicable (mesh); Gate C.
- **Dependencies:** P2-1.

### P2-6 — HeightField >8-bit + sub-shape lookup
- **Goal:** Build HeightField with `mBitsPerSample=16`; test `GetSubShapeCoordinates`, `ProjectOntoSurface`, `SetHeights`/`GetHeights`, `IsNoCollision` holes (`cNoCollisionValue=FLT_MAX`); 16-bit material-index path (`SetMaterials` >256 materials returns false).
- **Files owned:** `src/Scenes.cpp` (HeightField build in MixedPrimitives/MeshHeightfield).
- **Verification:** Gate A; Gate B (compression/decompression precision under ASan); Gate E re-baseline.
- **Dependencies:** P2-1.

### P2-7 — StaticCompound + RotatedTranslated + decorator coverage
- **Goal:** Already partially covered; add a deeper nested compound (StaticCompound containing RotatedTranslated containing Box) and confirm `GetIntersectingSubShapes` / `CollectTransformedShapes` paths.
- **Files owned:** `src/Scenes.cpp`.
- **Verification:** Gate A; Gate B; Gate E re-baseline.
- **Dependencies:** P2-1, P2-4.

### P2-8 — MutableCompound + ModifyShapes + Vulkan instance sync
- **Goal:** Instantiate `MutableCompoundShape`; exercise `AddShape`/`RemoveShape`/`ModifyShape`/`ModifyShapes`/`AdjustCenterOfMass`; after mutation call `BodyInterface::NotifyShapeChanged`; confirm Vulkan per-body instance buffer is refreshed (instance data = body world transform, not shape geometry — sync on shape change).
- **Files owned:** `src/Scenes.cpp`, `src/PhysicsViewer.cpp` (instance sync hook point), `src/VulkanRenderer.cpp` (instance buffer update).
- **Verification:** Gate A; Gate B (race-condition doc: mutations must hold `BodyLockWrite`; viewer is single-threaded step so OK); Gate C; Gate E (live-edit changes hash — document as non-deterministic-by-design, not a Gate E failure).
- **Dependencies:** P2-7, P2-1.

### P2-9 — Scaled + OffsetCenterOfMass (decorators)
- **Goal:** Wrap a Box in `ScaledShape` (non-uniform + negative/mirrored scale) and `OffsetCenterOfMassShape`; test `IsValidScale`/`MakeScaleValid` boundary; confirm mass/inertia changes for OffsetCOM.
- **Files owned:** `src/Scenes.cpp`, `src/PhysicsViewer.cpp` (COM-offset render target if camera Focus uses COM).
- **Verification:** Gate A (watch `-Wconversion`/`-Wsign-conversion` on scale math); Gate B; Gate E re-baseline.
- **Dependencies:** P2-1.

### P2-10 — Full body/property matrix (motion type, damping, gravity factor, sensor, CCD)
- **Goal:** Add bodies covering `EMotionType::Kinematic`, `mIsSensor=true`, varied `mGravityFactor`, `mLinearDamping`/`mAngularDamping`, `mMotionQuality` CCD (FD-11 tunnelling rig), `mOverrideMassProperties`, `mAllowedDOFs`, `mCollisionGroup`.
- **Files owned:** `src/Scenes.cpp`, `src/PhysicsViewer.cpp` (kinematic/sensor rendering distinct?); `docs/phase2_shapes.md` (matrix).
- **Verification:** Gate A; Gate B; Gate D FD-11 (CCD anti-tunnelling: 500 m/s projectiles, 0 trials tunnelled / 100); Gate C.
- **Dependencies:** P2-1..P2-9 (all shapes available to attach properties to).

### P2-11 — Collision-layer bits campaign (16 → 32 → 64)
- **P2-11a:** Table-driven `BPLI`/`OVPF`/`OVBPF` (remove hardcoded `0`/`1` literals).
- **P2-11b:** `OBJECT_LAYER_BITS=32` CMake propagation; ABI descriptor `OLB=32`.
- **P2-11c:** `OBJECT_LAYER_BITS=64`; same verification.
- **Files owned:** `src/PhysicsViewer.cpp` (filters), `CMakeLists.txt` (Jolt `OBJECT_LAYER_BITS` cache var), `docs/phase2_shapes.md` (ABI lockstep note).
- **Verification:** Gate A each step; Gate B ASan; Gate E (state-hash `OLB` flag changes → blobs incompatible across steps, expected; within a step hash stable).
- **Dependencies:** P2-1..P2-10 (layer filters must be table-driven before widening bits).

---

## 6. Open questions

1. **Infinite PlaneShape rendering:** Jolt's Plane renders within `mHalfExtent` (default 1000 m → 2000 m quad). Options: (a) projected finite disc/grid centered on the body, (b) viewer-side infinite grid clipped to the frustum, (c) accept the large quad. Decision deferred; document in P2-3.
2. **EmptyShape sensor use:** Empty collides with nothing; recommended use is a kinematic/trigger body in a non-colliding layer. The viewer currently has no non-colliding layer (OVPF collides 1↔1). Need a layer policy before sensor bodies are useful. Deferred to P2-10/P2-11.
3. **MutableCompound live-edit UI surface:** `AddShape`/`RemoveShape`/`ModifyShapes` mutate sub-shape IDs ("SubShapeIDs of all other shapes can change"). A live-edit UI (gizmo to reposition sub-shapes) is deferred to Phase 5/7; Phase 2 only verifies physics correctness + instance sync.
4. **DebugRenderer backface culling:** `DrawGeometry` accepts `ECullMode` but discards it. Wireframe/backface visualization for Mesh/HeightField needs either cullMode honored in `DebugRenderer.cpp` or viewer-side triangle filtering. Deferred to P2-5.
5. **TriangleShape:** Present in headers (`EShapeSubType::Triangle`, convex group) but not in the brief's shape list and not instantiated by the viewer. Not covered by Phase 2; note as out-of-scope.
6. **Vulkan instance sync granularity:** `ModifyShapes` changes shape geometry/transform but Vulkan instances store per-body world transform; a shape-only change (no body transform change) may not need instance update, while a `ModifyShape` that moves a sub-shape changes the body's AABB but not necessarily its instance transform. Confirm sync condition in P2-8.

---

**Done criteria check:** `docs/phase2_shapes.md` created; tables 1-2 complete for all 16 in-scope shapes + 2 bases; slices P2-1..P2-11 with file ownership + verification per slice; no existing file modified.
