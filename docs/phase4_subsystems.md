# Phase 4 — Jolt v5.7.0 Advanced Subsystems Gap Analysis (Soft Bodies, Vehicles, Characters, Buoyancy/Force Fields, Compute)

**Scope:** research/spec only — no code changes.  
**Artifact:** `/home/cam/jolt_viewer/docs/phase4_subsystems.md` (new file; no existing file touched).  
**Jolt version:** v5.7.0, pinned `GIT_TAG v5.7.0` (`CMakeLists.txt:62`), `JPH_VERSION_MAJOR/MINOR/PATCH = 5/7/0` (`build/_deps/joltphysics-src/Jolt/Core/Core.h:8-10`). Headers measured at `build/_deps/joltphysics-src/Jolt/Physics/{SoftBody,Vehicle,Character}/`, `.../Physics/Body/Body.h`, `.../Compute/`.  
**Viewer today:** 6 scenes (`docs/scene_spec.md` §1: mixed_primitives, box_stack, compound_hull, constraints, mesh_heightfield, soft_body). Soft body is the only Phase 4-relevant scene; it exists today. Vehicle / Character / Buoyancy / Compute are absent (~zero hits — evidence in §1).

> Conventions follow `docs/fidelity_suite.md` and `docs/phase2_shapes.md` / `docs/phase3_constraints.md`: SI units throughout (length m, mass kg, force N, torque N·m, angle rad unless stated, velocity m/s, angular velocity rad/s, gravity −9.81 m/s²). Numbering style `P4-n` mirrors `P2-n` / `P3-n` from the sibling phase docs. Gate verbs (Gate A–E) follow `docs/gates.md`: **Gate A** = zero-warning strict Debug+Release build; **Gate B** = ASan+UBSan clean headless run of every scene; **Gate C** = Lavapipe + `VK_LAYER_KHRONOS_validation`, 0 errors/0 warnings; **Gate D** = physics fidelity suite; **Gate E** = determinism state-hash stable across runs (hashes only comparable at equal `--threads`/`JV_THREADS`).

---

## 0. Inventory count

| Subsystem | Header dir | Headers |
|-----------|-----------|---------|
| Soft bodies | `Jolt/Physics/SoftBody/` | SoftBodyContactListener.h, SoftBodyCreationSettings.{h,cpp}, SoftBodyManifold.h, SoftBodyMotionProperties.{h,cpp}, SoftBodyShape.{h,cpp}, SoftBodySharedSettings.{h,cpp}, SoftBodyUpdateContext.h, SoftBodyVertex.h |
| Vehicles | `Jolt/Physics/Vehicle/` | VehicleConstraint.{h,cpp}, VehicleAntiRollBar.{h,cpp}, VehicleCollisionTester.{h,cpp}, VehicleController.{h,cpp}, VehicleDifferential.{h,cpp}, VehicleEngine.{h,cpp}, VehicleTrack.{h,cpp}, VehicleTransmission.{h,cpp}, Wheel.{h,cpp}, WheeledVehicleController.{h,cpp}, MotorcycleController.{h,cpp}, TrackedVehicleController.{h,cpp} |
| Characters | `Jolt/Physics/Character/` | CharacterBase.{h,cpp}, Character.{h,cpp}, CharacterVirtual.{h,cpp}, CharacterID.h |
| Buoyancy | `Jolt/Physics/Body/Body.h`, `.../Body/BodyInterface.h`, `.../Collision/Shape/Shape.h`, `.../Collision/Shape/PolyhedronSubmergedVolumeCalculator.h` | ApplyBuoyancyImpulse + GetSubmergedVolume + submerged-volume calculator |
| Compute | `Jolt/Compute/ComputeSystem.h`, `.../Compute/VK/ComputeSystemVK.h`, `.../Compute/CPU/ComputeSystemCPU.h`, `Jolt/Shaders/Hair*.hlsl` | ComputeSystem (abstract), CreateComputeSystemVK, CreateComputeSystemCPU, ComputeSystemVK, ComputeSystemCPU, hair shaders |

`EShapeType` (`Shape.h:55-72`) includes `SoftBody` as a shape group; `EConstraintSubType` (`Constraint.h:33-54`) includes `Vehicle` alongside the 12 rigid constraints (Phase 3). Neither Vehicle nor Character nor Compute is referenced anywhere in the viewer source tree today (§1).

---

## 1. Per-subsystem catalog

Each row: **Subsystem | Key classes/settings (header:line) | Viewer today (used/absent, evidence) | Gap | Phase 4 slice**.

### (a) Soft bodies — cloth sheets, volumetric tets, pressure, Cosserat rods

| Subsystem | Key classes / settings (header:line) | Viewer today | Gap | Phase 4 slice |
|-----------|--------------------------------------|--------------|-----|---------------|
| Soft body core | `SoftBodySharedSettings` (`SoftBodySharedSettings.h:15`): `EBendType::{None, Distance, Dihedral}` (:21-26), `ELRAType::{None, EuclideanDistance, GeodesicDistance}` (:29-34), `VertexAttributes{mCompliance, mShearCompliance, mBendCompliance, mLRAType, mLRAMaxDistanceMultiplier}` (:39-50), `CreateConstraints(...)` (:57), `CalculateEdgeLengths` (:60), `CalculateRodProperties` (:64), `CalculateLRALengths` (:68), `CalculateBendConstraintConstants` (:71), `CalculateVolumeConstraintVolumes` (:74), `CalculateSkinnedConstraintNormals` (:77), `Optimize` (:93), `sCreateCube` (:124); `Vertex{mPosition,mVelocity,mInvMass}` (:127), `Face{mVertex[3],mMaterialIndex}` (:141), `Edge{mVertex[2],mRestLength,mCompliance}` (:157), `DihedralBend{mVertex[4],mCompliance,mInitialAngle}` (:191), `Volume{mVertex[4],mSixRestVolume,mCompliance}` (:208), `InvBind` (:225), `SkinWeight` (:239), `Skinned{cMaxSkinWeights=4}` (:253-277), `LRA` (:289), `RodStretchShear{mVertex[2],mLength,mInvMass,mCompliance,mBishop}` (:312), `RodBendTwist{mRod[2],mCompliance,mOmega0}` (:331); arrays mVertices/mFaces/mEdgeConstraints/mDihedralBendConstraints/mVolumeConstraints/mSkinnedConstraints/mInvBindMatrices/mLRAConstraints/mRodStretchShearConstraints/mRodBendTwistConstraints/mMaterials (:347-357) | **Used:** `SoftBody` scene (`src/Scenes.cpp:256-276`). Builds a 17×17 cloth grid (289 vertices, faces = 2×(n−1)² = 512 triangles) via `sbss.mVertices`/`.mFaces`, `CalculateEdgeLengths`, `CalculateBendConstraintConstants`, `CalculateVolumeConstraintVolumes`, `Optimize`; single soft body at (0,3,0) on `LAYER_MOVING`, ground + static box. No pinning, no pressure (`mPressure=0` default), no double-sided faces (`mFacesDoubleSided=false`), no rods, no skinning, no LRA. | Cloth works but is single-layer, single-sided, no pressure, no pinning, no rods, no tets, no skinning. Volumetric tets, Cosserat rods, pressure, double-sided collision, skinned constraints, LRA all untouched. | P4-1 |
| Soft body creation | `SoftBodyCreationSettings` (`SoftBodyCreationSettings.h:17`): `mSettings` (:49), `mPosition` (:51), `mRotation` (:52), `mUserData` (:55), `mObjectLayer` (:58), `mCollisionGroup` (:59), `mNumIterations` (:61), `mLinearDamping` (:62), `mMaxLinearVelocity` (:63), `mRestitution` (:64), `mFriction` (:65), `mPressure` (:66), `mGravityFactor` (:67), `mVertexRadius` (:68), `mUpdatePosition` (:69), `mMakeRotationIdentity` (:70), `mAllowSleeping` (:71), `mFacesDoubleSided` (:72) | Used via `CreateSoftBody(sbcs)` at `src/Scenes.cpp:274`. `mPressure` left at 0; `mFacesDoubleSided` left false. | Pressure and double-sided flags never exercised. | P4-1 |
| Soft body contact | `SoftBodyManifold` (`SoftBodyManifold.h:12`): `GetVertices`, `HasContact`, `GetLocalContactPoint`, `GetContactNormal`, `GetContactBodyID`, `GetNumSensorContacts`, `GetSensorContactBodyID` | Absent — no contact-listener / manifold viz for soft bodies in the viewer. | Sensor-contact reporting (soft-body ↔ sensor) not visualized; `SoftBodyContactListener` (`SoftBodyContactListener.h`) unused. | P4-1 |

Soft-body scene body/face counts today: `n=17` → 289 vertices, 512 faces (two triangles per quad), single soft body, no pinning, no materials beyond default, debug draw via generic `Shape::Draw` (lines only for the wireframe cloth edges, no per-vertex contact normals).

### (b) Vehicles — wheeled / tracked / motorcycle, engine settings round-trip

| Subsystem | Key classes / settings (header:line) | Viewer today | Gap | Phase 4 slice |
|-----------|--------------------------------------|--------------|-----|---------------|
| Vehicle constraint | `VehicleConstraintSettings` (`VehicleConstraint.h:23`): `mUp` (:31), `mForward` (:32), `mMaxPitchRollAngle` (:33), `mWheels` (`Array<WheelSettings>`) (:34), `mAntiRollBars` (:35), `mController` (`Ref<VehicleControllerSettings>`) (:36). `VehicleConstraint` class (:65): `SetMaxPitchRollAngle` (:76), `SetVehicleCollisionTester` (:80), `SetCombineFriction` (:88), `SetPreStepCallback/PostCollideCallback/PostStepCallback` (:93-111), `OverrideGravity` (:114), `GetWheel` (:144), `GetWheelLocalTransform` (:158), `DrawConstraint`/`DrawConstraintLimits` (:196-197) | **Absent:** zero grep hits for `VehicleConstraint`/`Vehicle` in `src/`, `include/`, `tests/`. `EConstraintSubType::Vehicle` exists (`Constraint.h:33-54`) but is never instantiated. | Whole vehicle subsystem unused: no wheeled/tracked/motorcycle controller, no suspension, no tire friction curves, no anti-roll bar. | P4-4 |
| Wheeled vehicle | `WheelSettings` (`Wheel.h:18`): `mPosition` (:29), `mSuspensionForcePoint` (:30), `mSuspensionDirection` (:31), `mSteeringAxis` (:32), `mWheelUp` (:33), `mWheelForward` (:34), `mSuspensionMin/MaxLength` (:35-36), `mSuspensionPreloadLength` (:37), `mSuspensionSpring` (:38), `mRadius` (:39), `mWidth` (:40), `mEnableSuspensionForcePoint` (:41). `WheelSettingsWV` (`WheeledVehicleController.h:19`): `mInertia` (:31), `mAngularDamping` (:32), `mMaxSteerAngle` (:33), `mLongitudinalFriction` (`LinearCurve`) (:34), `mLateralFriction` (`LinearCurve`) (:35), `mMaxBrakeTorque` (:36), `mMaxHandBrakeTorque` (:37). `WheeledVehicleControllerSettings` (:72): `mEngine` (:82), `mTransmission` (:83), `mDifferentials` (:84), `mDifferentialLimitedSlipRatio` (:85). `WheeledVehicleController` class (:89) | Absent. | Ackermann steering, anti-roll bar, differential, torque curve / transmission, longitudinal + lateral slip curves not exercised. | P4-4 |
| Engine settings (FD touchpoint) | `VehicleEngineSettings` (`VehicleEngine.h:20`): `mMaxTorque` (:34), `mMinRPM` (:35), `mMaxRPM` (:36), `mNormalizedTorque` (`LinearCurve`, RPM fraction→torque ratio) (:37), `mInertia` (:38), `mAngularDamping` (:39). `VehicleEngine` runtime (:43): `GetTorque(inAcceleration)` (:63), `ApplyTorque` (:68), `ApplyDamping` (:72), `SaveState`/`RestoreState` (:86-87) | Absent. | Engine `mInertia`/`mAngularDamping` serialization round-trip (SaveBinaryState/RestoreBinaryState) not exercised — FD-12-style determinism touchpoint for vehicle state. | P4-4 |
| Other controllers | `TrackedVehicleController` (`TrackedVehicleController.h`), `MotorcycleController` (`MotorcycleController.h`), `VehicleAntiRollBar` (`VehicleAntiRollBar.h`), `VehicleDifferential` (`VehicleDifferential.h`), `VehicleTransmissionSettings` (`VehicleTransmission.h:22`: mMode, mGearRatios, mShiftUp/DownRPM, mClutchStrength…) | Absent. | Tracked and motorcycle vehicle types unused. | P4-4 |

### (c) Characters — Character vs CharacterVirtual, stairs / floor-stick / slope, moving platforms, push bodies, CharacterVirtual-on-CharacterVirtual, contact-listener viz

| Subsystem | Key classes / settings (header:line) | Viewer today | Gap | Phase 4 slice |
|-----------|--------------------------------------|--------------|-----|---------------|
| Character (rigid-body) | `CharacterSettings` (`Character.h:16`): `mLayer` (:27), `mMass` (:30), `mFriction` (:33), `mGravityFactor` (:36), `mAllowedDOFs` (:39). `Character` class (:46): `PostSimulation(maxSeparationDistance, lockBodies)` (:74), `SetLinearAndAngularVelocity` (:77), `SetLinearVelocity` (:83), `AddImpulse` (:89), `SetShape(shape, maxPenetrationDepth)` (:126), `GetTransformedShape` (:129), `GetBodyID` (:92) | **Absent:** zero grep hits for `Character`/`CharacterVirtual` in `src/`, `include/`, `tests/`. | Rigid-body character (single capsule body, keyframed velocity control) unused. | P4-2 |
| CharacterVirtual (kinematic) | `CharacterVirtualSettings` (`CharacterVirtual.h:23`): `mID` (:34), `mMass` (:37), `mMaxStrength` (:40), `mShapeOffset` (:43), `mBackFaceMode` (:46), `mPredictiveContactDistance` (:47), `mMaxCollisionIterations` (:48), `mMaxConstraintIterations` (:49), `mMinTimeRemaining` (:50), `mCollisionTolerance` (:51), `mCharacterPadding` (:52), `mMaxNumHits` (:53), `mHitReductionCosMaxAngle` (:54), `mPenetrationRecoverySpeed` (:55), `mInnerBodyShape` (:61), `mInnerBodyIDOverride` (:65), `mInnerBodyLayer` (:68). `CharacterContactSettings` (:72). `CharacterContactListener` (:155): `OnContactAdded` (:172), `OnContactPersisted` (:178), `OnContactRemoved` (:185), `OnCharacterContactAdded` (:191), `OnContactSolve` (:210), `OnAdjustBodyVelocity` (:163) (conveyor/dampener). `CharacterVirtual` class (:268): `Update(dt,gravity,…)` (:395), `WalkStairs(dt,stepUp,stepForward,…)` (:414), `StickToFloor(stepDown,…)` (:426), `ExtendedUpdate(dt,gravity,settings,…)` (:451), `CanWalkStairs(vel)` (:400), `SetListener` (:291), `SetCharacterVsCharacterCollision` (:297), `GetActiveContacts` (:511), `HasCollidedWith` (:514). `ExtendedUpdateSettings` struct (:429): mStickToFloorStepDown, mWalkStairsStepUp (0.4 m), mWalkStairsMinStepForward, … | Absent. | No kinematic character, no stairs/floor-stick/slope handling, no moving-platform support, no push-body (max strength), no CharacterVirtual-on-CharacterVirtual collision, no contact-listener visualization. | P4-2 |
| Character-vs-character | `CharacterVsCharacterCollision` (`CharacterVirtual.h:219`), `CharacterVsCharacterCollisionSimple` (:246) | Absent. | Character-vs-character collision requires app-side registration (brute-force loop provided). | P4-2 |
| Shape scaling | `CharacterBase` (`CharacterBase.h:49`): `mShape` (`RefConst<Shape>`), `GetShape()` (:85). `Character::SetShape` (`Character.h:126`), `CharacterVirtual::SetShape` (`CharacterVirtual.h:469`) | Absent. | Character shape scaling (e.g. crouch/stance via `ScaledShape` or `SetShape` swap) not covered; rotated-shape scaling interplay untested. | P4-2 |

### (d) Buoyancy / force fields — ApplyBuoyancyImpulse fluid model, waves/drag, custom force application points

| Subsystem | Key classes / settings (header:line) | Viewer today | Gap | Phase 4 slice |
|-----------|--------------------------------------|--------------|-----|---------------|
| Buoyancy impulse | `Body::ApplyBuoyancyImpulse(surfacePosition, surfaceNormal, buoyancy, linearDrag, angularDrag, fluidVelocity, gravity, deltaTime)` (`Body.h:245`); `BodyInterface::ApplyBuoyancyImpulse(bodyID, …)` (`BodyInterface.h:231`). Buoyancy factor doc: 1 = neutral, <1 sinks, >1 floats (`Body.h:238-239`) | **Absent:** zero grep hits for `ApplyBuoyancyImpulse`/`Buoyancy` in `src/`, `include/`, `tests/`. | No buoyancy / fluid-surface / force-field application anywhere in the viewer. | P4-3 |
| Submerged volume | `Shape::GetSubmergedVolume(transform, scale, surfacePlane, outTotalVolume, outSubmergedVolume, outCenterOfBuoyancy)` (`Shape.h:289`); overridden per shape (Sphere, Box, ConvexHull, ConvexShape, CompoundShape, SoftBodyShape, …); `MeshShape`/`HeightFieldShape`/`PlaneShape` assert "Not supported"; `PolyhedronSubmergedVolumeCalculator` (`PolyhedronSubmergedVolumeCalculator.h:288-294`) | Absent. | `GetSubmergedVolume` never called by viewer; no fluid plane, no wave model, no drag beyond linear/angular drag params. | P4-3 |
| Custom force application | `BodyInterface::ApplyForce` / `AddImpulse` (guidance: apply at COM vs at contact point; torque = r × F) — viewer uses `MakeBody`/`AddImpulse` only for rigid bodies | Absent for buoyancy context. | No custom force-application points (e.g. thruster at body offset) demonstrated. | P4-3 |

### (e) Compute — ComputeSystemVK init/fallback, host-memory fallback, strand-hair demo requirements

| Subsystem | Key classes / settings (header:line) | Viewer today | Gap | Phase 4 slice |
|-----------|--------------------------------------|--------------|-----|---------------|
| Compute abstraction | `ComputeSystem` (`ComputeSystem.h:15`, abstract, RTTI): `CreateComputeShader(name, groupSize)` (:24), `CreateComputeBuffer(type,size,stride,data)` (:27), `CreateComputeQueue()` (:30), `mShaderLoader` callback (:34). `CreateComputeSystemVK()` (:41, under `JPH_USE_VK`), `CreateComputeSystemCPU()` (:47, under `JPH_USE_CPU_COMPUTE`), `CreateComputeSystem()` fallback → "Not implemented" error (:74) | **Absent:** `JPH_USE_VK OFF` (`CMakeLists.txt:54`), `JPH_USE_CPU_COMPUTE OFF` (`CMakeLists.txt:55`). Zero grep hits for `ComputeSystem`/`Compute` in `src/`, `include/`, `tests/`. `CreateComputeSystem()` resolves to the else-branch "Not implemented". | No GPU compute at all. No hair/strand simulation. | P4-5 |
| VK compute | `ComputeSystemVK` (`ComputeSystemVK.h:17`): `Initialize(physicalDevice, vkGetDeviceProcAddr, device, computeQueueIndex, outResult)` (:23), `Shutdown` (:24), `GetDevice` (:32), pure-virtual `CreateBuffer/FreeBuffer/MapBuffer/UnmapBuffer` (:35-38), device function pointers incl. `mVkSetDebugUtilsObjectNameEXT` (:79 — `VK_EXT_debug_utils` pointer present), `mDummyBuffer` (:95) | Header exists in the fetched Jolt source but is `#ifdef JPH_USE_VK`-guarded and disabled in the viewer build. | Enabling requires app-side Vulkan device/queue hand-off (viewer already owns a Vulkan device via `VulkanRenderer.cpp`), shader module creation, and a HLSL→SPIR-V cross-compile pipeline. | P4-5 |
| CPU compute fallback | `ComputeSystemCPU` (`ComputeSystemCPU.h:18`, under `JPH_USE_CPU_COMPUTE`): `RegisterShader(name, createShader)` (:30-33), `mShaderRegistry` (:36-37) | Disabled (`JPH_USE_CPU_COMPUTE OFF`). | Host-memory fallback not available; no deterministic CPU reference for GPU-vs-CPU hash comparison. | P4-5 |
| Hair / strands | `Jolt/Shaders/Hair*.hlsl` (HairIntegrate, HairUpdateVelocity, HairCalculateRenderPositions, HairSkinVertices, HairApplyGlobalPose, …), `HairWrapper.{h,cpp}` | Not referenced by viewer. | Jolt provides the GPU compute shader kernels; the app must write guide/render strands, scalp skinning, strand→mesh skinning, and the DXC/spirv-cross compile pipeline. Jolt does **not** provide a ready hair renderer. | P4-5 |

**Viewer usage evidence (measured, not assumed):**
- `grep -rn "Vehicle\|Character\|Buoyancy\|ComputeSystem\|ApplyBuoyancy\|SoftBody" src/ include/ tests/` → only `SoftBody` appears (the `SoftBody` scene + 2 `#include`s at `src/Scenes.cpp:42-43`). Vehicle / Character / Buoyancy / Compute: **0 matches** in all three directories.
- `docs/scene_spec.md` §1 lists 6 scenes; only `soft_body` (§6) touches Phase 4 territory.

---

## 2. Build-system impact

### 2.1 Current viewer CMake Jolt options (`CMakeLists.txt`)

| Option | Value | Location | Meaning |
|--------|-------|----------|---------|
| `JPH_USE_VK` | OFF | :54 | Viewer uses the CPU debug renderer, not Jolt's GPU compute |
| `JPH_USE_CPU_COMPUTE` | OFF | :55 | No CPU compute fallback |
| `DISABLE_CUSTOM_ALLOCATOR` | ON | :58 | malloc/free instead of Jolt's custom allocator (heap-corruption workaround) |
| `CPP_RTTI_ENABLED` | ON | :57 | `pv::DebugRenderer` subclasses `JPH::DebugRenderer` and needs its typeinfo |
| `JPH_USE_DX12/MTL` (Jolt CMake) | ON by default | `Build/CMakeLists.txt:119,125` | Jolt's own defaults; viewer overrides VK/CPU_COMPUTE to OFF |
| `ENABLE_OBJECT_STREAM` (Jolt CMake) | ON by default | `Build/CMakeLists.txt:107` | RTTI attribute info + binary state save/load |

Jolt's own CMake defaults (`Build/CMakeLists.txt:122` `JPH_USE_VK ON`, :128 `JPH_USE_CPU_COMPUTE ON`) are overridden to OFF by the viewer cache `FORCE` sets. The viewer's own shaders are GLSL (compiled with `glslangValidator`, `CMakeLists.txt:94-116`); Jolt's compute/hair shaders are HLSL (`Jolt/Shaders/Hair*.hlsl`) and require a DXC + spirv-cross pipeline for Vulkan/Metal (per Jolt `Build/README.md` / `AGENTS.md`).

### 2.2 What enabling each subsystem needs

| Subsystem | CMake / build change | Additional tooling |
|-----------|----------------------|--------------------|
| Soft bodies | None — `JPH_USE_VK`/`CPU_COMPUTE` irrelevant; soft body is core physics, always compiled | None (already builds; soft-body scene exists) |
| Characters | None — core physics | None |
| Buoyancy | None — core physics (`Body::ApplyBuoyancyImpulse`) | None |
| Vehicles | None — core physics | None |
| Compute | `JPH_USE_VK=ON` (and/or `JPH_USE_CPU_COMPUTE=ON`) in viewer CMake; Jolt `Build/CMakeLists.txt` must build `ComputeSystemVK`/`ComputeSystemCPU` + `Jolt/Shaders` HLSL sources | **dxc** for HLSL→DXIL/spirv-cross for SPIR-V; `VK_EXT_debug_utils` for debug-naming (`ComputeSystemVK.h:79` pointer `mVkSetDebugUtilsObjectNameEXT`) |

### 2.3 dxc availability result

```
$ which dxc        → /usr/bin/dxc   (exit 0)
$ dxc --version    → (empty output, exit 0)
$ cat /usr/bin/dxc → #!/bin/bash\nexit 0   (19-byte stub, non-functional)
```

**dxc is present as a 19-byte stub that exits 0 without doing any compilation.** It cannot cross-compile HLSL → SPIR-V/DXIL. Real HLSL compilation for Vulkan compute is therefore **not available** in this environment. `glslangValidator` and `glslc` **are** available (`/usr/bin/glslangValidator`, `/usr/bin/glslc`) but only compile GLSL — Jolt's compute/hair shaders are HLSL. Lavapipe ICD (`lvp_icd.json`) is present for headless Vulkan CI.

Contingency for P4-5 (compute): keep `JPH_USE_VK=OFF` for the initial slice; gate compute behind "dxc present AND functional" check. If dxc remains a stub, the compute slice can only compile the CPU fallback (`JPH_USE_CPU_COMPUTE=ON`) as a host reference, or be deferred with GPU compute as a documented build-risk isolation item (compute is intentionally the last slice precisely for this).

### 2.4 RTTI / object-stream needs for VehicleEngineSettings serialization

`VehicleEngineSettings` (`VehicleEngine.h:20`) uses `JPH_DECLARE_SERIALIZABLE_NON_VIRTUAL` and implements `SaveBinaryState`/`RestoreBinaryState` (:29-32); `VehicleEngine` runtime adds `SaveState`/`RestoreState` (:86-87) for `StateRecorder` replay. Round-tripping `mInertia`/`mAngularDamping` (the FD touchpoint) requires `ENABLE_OBJECT_STREAM=ON` (Jolt default, :107) for the settings' binary state, and the viewer's `StateRecorder` path (`PhysicsViewer.cpp:1212+`, JVSR header + payload) for runtime state. `CPP_RTTI_ENABLED=ON` is already set (`CMakeLists.txt:57`) and is required because `pv::DebugRenderer` subclasses `JPH::DebugRenderer`.

### 2.5 ABI signature impact (JVSR)

`PhysicsViewer.cpp` builds the ABI descriptor string (`AbiDescriptorString`, :1076-1118) covering `OLB` (`JPH_OBJECT_LAYER_BITS`), `DP` (double precision), `PE` (profile), `OS` (object stream), `TS` (track simulation stats), `CPD` (cross-platform deterministic). It is hashed FNV-1a (:1064-1072) and written into the 56-byte JVSR header (`WriteU32LE(header+12, abi_hash)`, :1242) and verified on load (:1306-1329). `JPH_VERSION_ID` is written at header+12 (`JPH_VERSION_ID` = 50700 for v5.7.0, :1241).

Enabling Vulkan/compute does **not** itself add a flag to `AbiDescriptorString` today (no `VK` flag field). However, changing solver behavior (e.g. compute-backed hair/soft-body) changes simulation output → new state-hash goldens (Gate E). Enabling `JPH_USE_VK`/`JPH_USE_CPU_COMPUTE` changes which compute kernels are linked but not the physics ABI fields listed above; the ABI hash stays stable unless `OLB`/`DP`/`PE`/`OS`/`TS`/`CPD` change. **Re-baseline procedure:** after any build-flag change that touches simulation output, regenerate Gate E goldens with `JV_THREADS=1` hash-twice (`h1==h2`) at pinned thread count, record the new `JPH_VERSION_ID` + ABI hash in the report, and mark previous JVSR blobs as ABI-incompatible (the loader rejects `jolt_version_id` or `abi_hash` mismatches at :1298-1329).

---

## 3. Proposed ordered slices P4-1 … P4-5

Ordering rationale: soft-body first (scene already exists, no new build flags), then characters (no vehicle/compute deps, pure core physics), then buoyancy (core physics, isolated), then vehicles (core physics but larger API surface), then compute last (build-risk isolation: dxc stub, Vulkan compute pipeline, `JPH_USE_VK` flip). Each slice is atomic, Gate-A/B/C/D/E-verifiable, and lists files owned. Dependencies reference Phase 2/3 slices only where a prior phase delivers a building block (none are strict prerequisites for P4-1..P4-3; P4-5 is independent).

> Gate verbs per `docs/gates.md`. Hash-twice = `JV_THREADS=1 ./build/jolt_viewer --headless --scene <S> --steps 120 --hash-state` run twice, `h1 == h2` (hashes only comparable at equal thread count). `png_check` via `scripts/png_check.py` → PASS. ASan run = Gate B build + headless scene frames.

### P4-1 — Soft-body expansion (cloth, pressure, double-sided, rods, tets, skinning)

- **Goal:** Expand the existing `SoftBody` scene beyond the single 17×17 single-sided cloth: add pressure (`mPressure`), double-sided faces (`mFacesDoubleSided=true`), Cosserat rods (`RodStretchShear`/`RodBendTwist` via `CalculateRodProperties`), a volumetric tet mesh (`Volume` constraints via `CalculateVolumeConstraintVolumes`), vertex pinning (kinematic vertices / `mUpdatePosition=false`), and `SoftBodyManifold`/contact-listener visualization (contact normals per vertex). Confirm `SoftBodySharedSettings::Optimize()` is called (viewer already does, `Scenes.cpp:272`).
- **Files owned:** `src/Scenes.cpp` (soft-body build block `:261-276`), `include/PhysicsViewer/Scenes.h` (no change if reusing the `SoftBody` SceneId), `src/DebugRenderer.cpp` only if per-vertex contact-normal lines are added (deferred — open question Q1).
- **Verification:** Gate A Debug+Release; Gate B ASan headless `SoftBody` 120 frames (soft bodies are a known ASan risk — heap history); Gate C Lavapipe; Gate D soft-body-stays-above-floor (existing Gate D criterion); Gate E hash-twice on `SoftBody` (new golden — bodies/constraints changed, expected). Verify pinning: pinned vertices do not move; pressure inflates the cloth/tet; double-sided collides from both sides.
- **Dependencies:** Phase 2 P2-1 (primitives present) only; no Phase 3 dependency. Build flags: none (`JPH_USE_VK`/`CPU_COMPUTE` stay OFF).

### P4-2 — Characters (Character + CharacterVirtual)

- **Goal:** Add a `Character` (rigid-body capsule, `PostSimulation`/`SetLinearVelocity`/`AddImpulse`) and a `CharacterVirtual` (kinematic, `Update`/`WalkStairs`/`StickToFloor`/`ExtendedUpdate`) scene. Exercise stairs (`WalkStairs`), floor-stick (`StickToFloor`), slope clamping (`CancelVelocityTowardsSteepSlopes`), moving platforms (character on a kinematic body, `OnAdjustBodyVelocity`/`OnContactSolve` for ground velocity), push bodies (`mMaxStrength`, `CharacterContactSettings.mCanReceiveImpulses`), CharacterVirtual-on-CharacterVirtual (`CharacterVsCharacterCollisionSimple`), and `CharacterContactListener` contact viz (add/remove/persist/solve callbacks → `addLine` via existing `DrawLine` path). Shape scaling via `SetShape` swap (stance) — note rotated-shape scaling is an open question (Q4).
- **Files owned:** `include/PhysicsViewer/Scenes.h` (`SceneId::CHARACTER`, count 6→7 at `Scenes.cpp:96`), `src/Scenes.cpp` (character authoring), `src/PhysicsViewer.cpp` (retain `Ref<Character>`/`Ref<CharacterVirtual>`, per-step drive/Update call, teardown on scene reload). `DebugRenderer.h/.cpp` untouched (contact viz via `DrawLine`).
- **Verification:** Gate A; Gate B (character lifetime across scene rebuilds — clear on `BuildScene`); Gate C on new `Character` scene; Gate E hash-twice with `JV_THREADS=1` pinned (pose/step is a pure function of step index — no wall-clock, no unseeded RNG). Verify WalkStairs/StickToFloor succeed on a stair rig; character-on-character contact does not interpenetrate > `mCollisionTolerance`.
- **Dependencies:** None from Phase 2/3 strictly (capsule shape present P2-1). `P2-9 OffsetCenterOfMassShape` is a soft dependency (nicer limb COM authoring, not required).

### P4-3 — Buoyancy / force fields

- **Goal:** Add a buoyancy scene: a body partially submerged in a fluid plane, driven by `BodyInterface::ApplyBuoyancyImpulse(bodyID, surfacePosition, surfaceNormal, buoyancy, linearDrag, angularDrag, fluidVelocity, gravity, dt)` each step (wake-on-apply per `Body.h:235` doc). Compute `GetSubmergedVolume` (`Shape.h:289`) to get submerged volume + center of buoyancy for the impulse. Demonstrate buoyancy factor 1 (neutral) / <1 (sinks) / >1 (floats), linear + angular drag, and a custom force-application point (thruster at body offset, torque = r × F) via `BodyInterface::ApplyForce`. No waves (no fluid-surface sim in Jolt core — plane only).
- **Files owned:** `include/PhysicsViewer/Scenes.h` (`SceneId::BUOYANCY`, 7→8), `src/Scenes.cpp` (buoyancy rig). `PhysicsViewer.cpp` only if a per-frame `ApplyBuoyancyImpulse` hook is needed in the step loop (prefer scene-owned step callback to keep `PhysicsViewer.cpp` stable).
- **Verification:** Gate A; Gate B; Gate C; Gate E hash-twice (`JV_THREADS=1`). Verify neutral body neither sinks nor rises, <1 sinks to rest on a floor plane (none — falls, that's the point), >1 floats; drag damps velocity; thruster offset produces angular acceleration.
- **Dependencies:** None.

### P4-4 — Vehicles (wheeled, tracked, motorcycle, engine round-trip)

- **Goal:** Add a wheeled vehicle scene (`VehicleConstraintSettings` + `WheeledVehicleControllerSettings` with `mEngine`/`mTransmission`/`mDifferentials`, `WheelSettingsWV` with `mLongitudinalFriction`/`mLateralFriction` curves, `mInertia`/`mAngularDamping`, anti-roll bars). Exercise suspension, steering (`mMaxSteerAngle`), drive/brake inputs (`SetDriverInput`), and engine `mInertia`/`mAngularDamping` serialization round-trip (`SaveBinaryState`/`RestoreBinaryState` — FD touchpoint). Add tracked (`TrackedVehicleController`) and motorcycle (`MotorcycleController`) rigs if scene space allows. `DrawConstraint`/`DrawConstraintLimits` for the vehicle constraint via the existing `DrawLine` path.
- **Files owned:** `include/PhysicsViewer/Scenes.h` (`SceneId::VEHICLE`, 8→9), `src/Scenes.cpp` (vehicle authoring, typed `static_cast<WheeledVehicleController*>` for motor/target setup at build time — no runtime `pv_*` ABI in this slice), `src/PhysicsViewer.cpp` (retain `Ref<VehicleConstraint>`, teardown on reload).
- **Verification:** Gate A (watch `-Wconversion` on rad/s targets, slip-curve math); Gate B; Gate C; Gate E hash-twice with build-time motor state pinned (deterministic). Verify vehicle drives forward under drive input, steers, and engine state round-trips through save/restore (hash equality across a save@k→restore→continue).
- **Dependencies:** Phase 2 P2-1 (cylinder for wheels present); Phase 3 P3-2 (hinge/slider vocabulary — vehicle wheels reuse `AxisConstraintPart`-like suspension parts, not a hard dep). Build flags: none.

### P4-5 — Compute (Vulkan compute + CPU fallback, strand-hair requirements)

- **Goal:** Stand up Jolt compute behind a feature flag. Flip `JPH_USE_VK=ON` (and/or `JPH_USE_CPU_COMPUTE=ON`) in viewer CMake; integrate `CreateComputeSystemVK()` (`ComputeSystem.h:41`) with the viewer's existing Vulkan device/queue (`VulkanRenderer.cpp`), implementing the pure-virtual `CreateBuffer/FreeBuffer/MapBuffer/UnmapBuffer` (`ComputeSystemVK.h:35-38`). Use `mVkSetDebugUtilsObjectNameEXT` (`ComputeSystemVK.h:79`) for debug-naming if `VK_EXT_debug_utils` is available. Add a host-memory CPU fallback (`ComputeSystemCPU`, `ComputeSystemCPU.h:18`) for deterministic reference. Document the strand-hair split: Jolt provides GPU compute kernels (`Jolt/Shaders/Hair*.hlsl` + `HairWrapper`); the app must write guide/render strands, scalp skinning, strand→mesh skinning, and the DXC/spirv-cross compile pipeline. No hair demo is required in this slice — only compute init + fallback + a trivial compute smoke shader.
- **Files owned:** `CMakeLists.txt` (`JPH_USE_VK`/`JPH_USE_CPU_COMPUTE` cache vars), `src/VulkanRenderer.cpp` (device/queue hand-off to `ComputeSystemVK::Initialize`), new `src/ComputeBridge.cpp/.h` (VK buffer/map wrappers + shader loader), `src/Scenes.cpp` (compute smoke scene, optional). `docs/phase4_subsystems.md` (this doc) records the dxc contingency.
- **Verification:** Gate A; Gate B (ASan — compute buffer lifetime across scene rebuilds); Gate C (Lavapipe headless, `VK_LAYER_KHRONOS_validation`, 0/0 — **only if** a functional Vulkan compute path exists; if dxc is still a stub, Gate C for compute is "N/A — dxc unavailable, deferred"); Gate E: GPU-vs-CPU hash divergence must be pinned per-backend (hashes comparable only within the same compute backend — open question Q5).
- **Dependencies:** None from Phase 1-4 (compute is isolated by design — that's why it's last). **Build-risk isolation:** if `JPH_USE_VK=ON` breaks the build or Lavapipe CI, it must not block P4-1..P4-4; compute can be reverted to OFF without touching other slices.
- **dxc contingency:** dxc is a non-functional stub (§2.3). HLSL→SPIR-V for Jolt's hair shaders cannot compile in this environment. Contingency: (a) keep `JPH_USE_VK=OFF` and ship compute as CPU-only reference; (b) or require a functional dxc/spirv-cross before enabling VK compute; (c) document GPU compute as a post-P4 follow-up. `glslangValidator`/`glslc` exist but cannot compile HLSL.

---

## 4. Risks / open questions

1. **Soft-body sensor contacts (`SoftBodyManifold`).** `SoftBodyManifold` (`SoftBodyManifold.h`) reports per-vertex contacts and sensor contacts (`GetNumSensorContacts`/`GetSensorContactBodyID`). The viewer has no `SoftBodyContactListener` and no manifold viz. Open: how to visualize per-vertex contact normals with the existing `DebugRenderer` (lines only?) — decision deferred (Q1 below).
2. **Cosserat rod rendering.** `RodStretchShear`/`RodBendTwist` carry orientation (`mBishop`, `mOmega0`) for orienting attached geometry. `DebugRenderer` draws lines/triangles only; rod orientation visualization would need a custom debug draw (cone/triad per rod). Open question Q1.
3. **Vehicle tire-model determinism under thread pinning.** Tire slip curves (`mLongitudinalFriction`/`mLateralFriction` `LinearCurve`) and differential torque distribution are solved iteratively; confirm determinism across `{1,2,4,8}` threads (`JV_THREADS` pinned per run; cross-thread-count equality is the Gate E rule, not a tolerance).
4. **CharacterVirtual shape scaling + rotated shapes.** `Character::SetShape`/`CharacterVirtual::SetShape` swap shapes (stance). `CharacterBase.mShape` (`CharacterBase.h:49`) + `mShapeOffset` (`CharacterVirtual.h:43`) interact with rotated shapes; scaling a rotated capsule via `ScaledShape` decorator is untested by the viewer (P2-9 absent). Open: does `GetTransformedShape` correctly reflect the scaled/rotated shape for collision?
5. **Compute fallback determinism (GPU vs CPU hash divergence).** `ComputeSystemVK` (GPU) vs `ComputeSystemCPU` (host reference) may produce different bit results. Hashes must be pinned **per backend** — a GPU hash and a CPU hash are not comparable. Open: choose which backend is the Gate E reference and document the divergence bound.
6. **dxc absence.** `/usr/bin/dxc` is a 19-byte `exit 0` stub (§2.3) — HLSL→SPIR-V cannot compile. `glslangValidator`/`glslc` compile GLSL only. Jolt's compute/hair shaders are HLSL. Contingency in §3 P4-5.
7. **Vehicle `SetConstraints` drift hooks** (Gear/RackAndPinion) — not strictly P4-4 unless gear/rack rigs are added; if added, must register hinges/slider before first step or rotational drift accumulates (carried from Phase 3 Q-P3-9).
8. **Body awake-on-apply for buoyancy.** `Body.h:235` doc: "If you want the body to wake up when it is sleeping, use `BodyInterface::ApplyBuoyancyImpulse` instead" of `GetSubmergedVolume`+manual force — confirm the viewer's sleeping bodies wake under buoyancy impulse (Gate B sleep/wake check).

### Open questions (deferred decisions)

- **Q1:** Soft-body contact-normal / rod-orientation visualization — `DebugRenderer` lines/triangles only; add per-vertex contact lines in `DebugRenderer.cpp`, or accept rod orientation as invisible in the viewer? Affects P4-1 scope.
- **Q2:** Should P4-1 add new SceneIds (e.g. `SOFT_BODY_TET`, `SOFT_BODY_RODS`) or extend the existing `SoftBody` scene? Precedent (phase2/phase3): extend existing scenes where possible, new SceneId only for a distinct mechanism. Recommendation: extend `SoftBody`; add new SceneIds only for tet/rod if they don't fit.
- **Q3:** Buoyancy fluid model — plane surface only (no waves) in v5.7.0 core; confirm no `FluidSurface`/`BuoyancyController` class exists (grep found none). Document as a limitation.
- **Q4:** Character rotated-shape scaling — `SetShape` + `mShapeOffset` interplay; does `ScaledShape` (P2-9 absent) need to land first for correct stance scaling? Soft dependency.
- **Q5:** Compute hash reference backend — GPU or CPU? Pin one for Gate E; document divergence bound for the other.

---

## 5. Done-criteria summary (for the doc itself)

- [x] `docs/phase4_subsystems.md` exists (this file).
- [x] Catalog covers all five subsystems with header-cited APIs (SoftBodySharedSettings/CreationSettings/Manifold; VehicleConstraint/Wheel/WheelSettingsWV/VehicleEngineSettings/WheeledVehicleController/TrackedVehicleController/MotorcycleController; Character/CharacterVirtual/CharacterVirtualSettings/CharacterContactListener/WalkStairs/StickToFloor; Body::ApplyBuoyancyImpulse/GetSubmergedVolume/PolyhedronSubmergedVolumeCalculator; ComputeSystem/ComputeSystemVK/ComputeSystemCPU + Hair*.hlsl).
- [x] Build-impact section with current CMake options, dxc availability result (stub, non-functional), RTTI/object-stream notes, JVSR ABI hash + re-baseline procedure.
- [x] Slices P4-1..P4-5 with file ownership + verification (Gate A/B/C/D/E, hash-twice at pinned `JV_THREADS`, png_check, ASan for soft-body/character) + Phase 2/3 dependencies.
- [x] Risks/open questions incl. sensor contacts, Cosserat rod rendering, tire determinism, CharacterVirtual scaling, compute fallback determinism, dxc contingency.
- [x] No existing file modified; no code changed.

---

**Top 5 gaps (viewer today):**
1. **Compute absent entirely** — `JPH_USE_VK=OFF`, `JPH_USE_CPU_COMPUTE=OFF`, `CreateComputeSystem()` → "Not implemented"; no hair/strand simulation (P4-5, build-risk isolated).
2. **Vehicles absent** — `EConstraintSubType::Vehicle` exists but never instantiated; no wheeled/tracked/motorcycle controller, suspension, tire curves, or engine round-trip (P4-4).
3. **Characters absent** — no `Character`/`CharacterVirtual`, no stairs/floor-stick/slope, no push bodies, no character-vs-character, no contact-listener viz (P4-2).
4. **Buoyancy absent** — `Body::ApplyBuoyancyImpulse`/`GetSubmergedVolume` never called; no fluid plane, drag, or custom force-application points (P4-3).
5. **Soft body is single-purpose** — 17×17 single-sided cloth, no pressure, no double-sided faces, no rods, no tets, no skinning, no pinning, no manifold/contact viz (P4-1 — scene exists, so this is an expansion not a greenfield).

**Slice titles:** P4-1 Soft-body expansion (pressure, double-sided, rods, tets, skinning, manifold viz); P4-2 Characters (Character + CharacterVirtual, stairs/floor-stick/slope, moving platforms, push bodies, CvC); P4-3 Buoyancy / force fields (ApplyBuoyancyImpulse, drag, custom force points); P4-4 Vehicles (wheeled/tracked/motorcycle, engine mInertia/mAngularDamping round-trip); P4-5 Compute (Vulkan compute init + CPU fallback, strand-hair requirements, dxc-contingent).

**dxc availability result:** `/usr/bin/dxc` exists but is a 19-byte stub (`#!/bin/bash\nexit 0`, exit 0, no compilation). **Non-functional** — HLSL→SPIR-V unavailable; `glslangValidator`/`glslc` present (GLSL only); Lavapipe ICD (`lvp_icd.json`) present.

**Open questions:** Q1 soft-body contact/rod viz (lines only?); Q2 extend `SoftBody` scene vs new SceneIds; Q3 buoyancy = plane only, no waves; Q4 CharacterVirtual rotated-shape scaling; Q5 compute hash reference backend (GPU vs CPU divergence, pin per-backend); Q6 dxc contingency.
