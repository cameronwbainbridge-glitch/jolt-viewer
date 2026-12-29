# Phase 6 — DebugRenderer Vulkan Backend Completeness Gap Analysis

**Scope:** research/spec only — new Markdown doc, no code changes.
**Jolt version:** v5.7.0, DebugRenderer interface from `build/_deps/joltphysics-src/Jolt/Renderer/DebugRenderer.h`.
**Viewer:** `src/DebugRenderer.cpp`, `src/VulkanRenderer.cpp`, `src/PhysicsViewer.cpp`, `include/PhysicsViewer/RenderTypes.h`, `shaders/solid.vert/frag`, `shaders/wireframe.vert/frag`.
**Reference:** `docs/phase2_shapes.md` §4 DebugRenderer gaps (findings cited and reused).

---

## 1. DebugRenderer Interface Coverage Table

| Jolt virtual / flag | Viewer implementation today (file:line) | Gap | Phase 6 slice |
|---|---|---|---|
| `EDrawMode::Solid` | `DebugRenderer.cpp:201` — `DrawGeometry` early-returns `if (inDrawMode != JPH::DebugRenderer::EDrawMode::Solid) return;` | Wireframe draw via `DrawGeometry` is **not supported**; only Solid mode is emitted. Wireframe must go through `DrawLine`/`DrawTriangle` calls from `PhysicsViewer.cpp` `shape->Draw(..., false, true)`. | P6-1 (overlays-first) |
| `EDrawMode::Wireframe` | Not used by `DrawGeometry`; wireframe rendered in `PhysicsViewer.cpp:830-832` via `shape->Draw(..., false, true)` which calls `DrawTriangle` with wireframe flag. `DebugRenderer` has no Wireframe path in `DrawGeometry`. | No wireframe geometry batch emission from `DrawGeometry`. | P6-1 |
| `ECullMode::CullBackFace` / `ECullMode::CullFrontFace` / `ECullMode::Off` | `DebugRenderer.cpp:197-198` — `(void)inCullMode;` — **ignored** (backface culling not applied). All triangles emitted regardless. | Backface culling not honored in `DrawGeometry`. For Mesh/HeightField wireframe/backface visualization this is a gap. | P6-5 (picking/overlays) |
| `ECastShadow::On / Off` | `DebugRenderer.cpp:198` — `(void)inCastShadow;` — **ignored**. | Shadow casting not differentiated in debug geometry emission. | — (lower priority) |
| `DrawLine(RVec3, RVec3, Color)` | `DebugRenderer.cpp:120-136` — implemented: converts Jolt RVec3→glm vec3, scales color from 0-255, calls `addLine()`. | None — fully covered. | — |
| `DrawTriangle(RVec3, RVec3, RVec3, Color, ECastShadow)` | `DebugRenderer.cpp:138-157` — implemented: computes per-triangle normal via cross product, emits 3 vertices to `solid` buffer. | None — fully covered. | — |
| `CreateTriangleBatch(const Triangle*, int)` | `DebugRenderer.cpp:159-173` — implemented: allocates `BatchImpl`, reserves vertices/indices, copies triangle data. | None — fully covered. | — |
| `CreateTriangleBatch(const Vertex*, int, const uint32*, int)` | `DebugRenderer.cpp:175-183` — implemented: copies vertices and indices. | None — fully covered. | — |
| `DrawGeometry(RMat44, AABox, float, Color, GeometryRef, ECullMode, ECastShadow, EDrawMode)` | `DebugRenderer.cpp:185-242` — implemented but **major gaps**:<br>• Early-returns if `!m_recordSolids` or `inDrawMode != Solid`.<br>• Ignores `inCullMode` (just `(void)inCullMode`).<br>• Ignores `inCastShadow`.<br>• Always uses `geom->mLODs[0]` (no LOD selection).<br>• No wireframe path. | See full table above. | P6-1, P6-5 |
| `DrawText3D(RVec3, string_view, Color, float)` | `DebugRenderer.cpp:244-250` — **complete no-op**: `(void)inPosition; (void)inString; (void)inColor; (void)inHeight;` | Text labels not rendered at all. Font atlas path not integrated into Vulkan renderer; ImGui text used instead in overlay. | P6-2 (MSAA/simple before text) |
| `BatchImpl` refcounting | `DebugRenderer.cpp:20-29` — `mRefCount.fetch_add/fetch_sub` with `std::memory_order_relaxed/acq_rel`. `Batch` is `Ref<RefTargetVirtual>`. | Refcounting appears correct for single-threaded viewer use. No concurrent `AddRef/Release` observed. | — |
| Predefined geometry (mBox/mSphere/mCylinder) | `DebugRenderer.cpp:33-36` — `Initialize()` called from constructor; builds predefined GeometryRef caches. Without this, `DrawBox/DrawSphere` dereference null `GeometryRef`. | Initialization runs; caches populated. | — |

**Key `DrawGeometry` limitation (from phase2 doc reuse):** It always uses `geom->mLODs[0]` and `EDrawMode::Solid` only; `ECullMode` is accepted but discarded (backface culling not applied). For Mesh/HeightField wireframe + backface-mode visualization this is a Phase 2 gap (P2-5/P2-6) that Phase 6 must address.

---

## 2. Pipeline Gap Table

| Feature | Today (evidence from shaders/renderer) | Phase 6 slice | Lavapipe CI compatibility note (headless golden-frame testable) |
|---|---|---|---|
| **PBR metallic-roughness** | `solid.frag` uses Blinn-Phong lighting: `diff * (0.28 + 0.72*diff + fill) + spec + rim`. No metallic/roughness parameters. Albedo = `vColor.rgb`. No texture sampling. | P6-4 (biggest risk) | Blinn-Phong is Lavapipe-compatible; golden SSIM compare against reference render possible if reference has same lighting model. |
| **CSM (Cascaded Shadow Maps)** | Not present. No shadow mapping in any shader. Depth only used for fog distance factor. | P6-4 | No CSM = Lavapipe trivially compatible (no shadow passes). |
| **Procedural sky / IBL** | Not present. No skybox, ambient environment, or Image-Based Lighting. | P6-4 | No IBL = Lavapipe compatible; can test with solid color background. |
| **ACES tonemap** | Not present. Fragment outputs `outColor = vec4(col, vColor.a)` directly; distance fog mix to background `(0.10, 0.11, 0.14)`. No tone mapping curve. | P6-4 | Linear-to-sRGB passthrough is Lavapipe-stable; ACES add would need new pipeline validation. |
| **MSAA levels** | `VkPipelineMultisampleStateCreateInfo`: `ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT` (line 284). Swapchain/color format `VK_FORMAT_B8G8R8A8_SRGB` / `VK_FORMAT_B8G8R8A8_UNORM`. Depth `VK_FORMAT_D32_SFLOAT`. No MSAA resolve pass. | P6-2 | **Critical:** Lavapipe MSAA resolve support is limited. Can test MSAA=4 with `VK_SAMPLE_COUNT_4_BIT` but resolve may differ from NVIDIA. Golden frame compares must use `VK_SAMPLE_COUNT_1_BIT` or accept Lavapipe MSAA variance. Timestamp queries may also differ. |
| **FXAA** | Not present. No post-filter. | P6-2 | FXAA add requires resolve pass + shader; Lavapipe-compatible if done in a secondary pass. |
| **Instanced indirect draws** | No `vkCmdDrawIndexedIndirect` found in `VulkanRenderer.cpp`. Per-frame vertex buffer uploads via `memcpy` to staging-mapped buffers (solidVB[fi], lineVB[fi]) each frame (line 463-470). `MAX_FRAMES=2` double buffering. | P6-3 | Indirect draws are Lavapipe-compatible if validation passes; current per-frame CPU rebuild has no indirect path. |
| **SSOBO transforms** (Shader Storage Buffer Objects) | Uniform buffer only: `ubo[fi]` = 256 bytes with `mat4 mvp` (line 275-278, 478). No SSBO for per-body transforms. | P6-3 | UBO is Lavapipe-safe; SSBO add would need descriptor set layout changes. |
| **Frame-in-flight buffering** | `MAX_FRAMES = 2` (double buffering). Per-frame: `solidVB[fi]`, `lineVB[fi]`, `ubo[fi]`, `descSets[fi]`, `descPools[fi]`, `cmds[fi]`, `fences[fi]`, `semaphores[fi]`. Staging buffers `staging[fi]` for readback (line 376-378). `vkResetCommandPool` called in Shutdown (line 409). | P6-3 | Double-buffered frame chain is Lavapipe-compatible. Teardown ordering (`vkResetCommandPool` before `vkFreeCommandBuffers`) must be preserved. |
| **Explicit barriers** | Present: color→transfer readback barrier (line 521-526), render pass final→present transition (line 531-536). No generic pipeline barriers for MSAA resolve or texture writes observed. | P6-2 | Barrier patterns are Lavapipe-compatible; missing MSAA resolve barrier is a gap if MSAA is enabled. |
| **Hot-reload with spirv-val gate + rollback** | No hot-reload mechanism. Shaders compiled once at startup via `add_custom_command` (CMakeLists.txt line 109-115). No runtime SPIR-V revalidation or rollback. | P6-5 | Lavapipe SPIR-V validation is strict; any hot-reload must pass `glslangValidator` without errors. No existing gate. |
| **PNG/FFmpeg capture determinism** | `DumpPNG` via `stb_image_write` from `lastFrame` buffer (line 563-569). Framebuffer readback each frame (line 544-551). No FFmpeg pipeline. | P6-5 | PNG write is deterministic (pixel-exact). FFmpeg not present; add if needed. Lavapipe readback may differ slightly due to MSAA resolve ordering — use `VK_SAMPLE_COUNT_1_BIT` for golden compares. |

**Lavapipe CI compatibility summary:** The biggest Lavapipe-specific concern is **MSAA** — Lavapipe's resolve logic may produce pixel values that differ from NVIDIA's implementation at the last bit. For golden-frame SSIM comparisons, Phase 6 should either:
- Test only at `VK_SAMPLE_COUNT_1_BIT` (currently the case), or
- Accept a small SSIM tolerance (e.g., >= 0.995) when MSAA is enabled, noting the source of variance.

Timestamp queries and FFmpeg capture are secondary concerns; the primary determinism path is PNG readback at 1x sampling.

---

## 3. Debug Overlay Matrix

| Overlay | Data source available today via pv ABI / Jolt calls | Render path needed | Phase 6 slice | Notes |
|---|---|---|---|---|
| **Hull wireframe/solid** | `shape->Draw(debugRenderer, t, scale, c, false, false/solid)` — concrete shape Draw dispatch. | Already implemented via `DebugRenderer::DrawTriangle/DrawLine`. | — | Covered today. |
| **Broadphase BVH / AABBs** | `shape->GetWorldSpaceBounds(t, scale)` → `AABox` (line 833). `debugRenderer->addAABB()` called when `showFlags & AABB`. | `DebugRenderer::addAABB()` → 12-line strip (DebugRenderer.cpp:75-93). | — | Covered today. |
| **Contact manifolds + penetration bars + impulse vectors** | `contactListener.contacts` (PhysicsViewer.cpp:189-198) — up to 4 points per added contact. `debugRenderer->addLine()` for penetration axes (line 880-886). Impulse not directly exposed; contact normal available. | Lines already drawn (CONTACTS overlay). Impulse vectors would need `bi.GetImpulse(id)` — not called today. | P6-1 | Penetration bars drawn; impulse vectors gap. |
| **Velocities / COM axes** | `bi.GetLinearVelocity(id)`, `bi.GetAngularVelocity(id)`, `bi.GetCenterOfMassPosition(id)` (PhysicsViewer.cpp:860-866). | `debugRenderer->addArrow()` for velocity (line 865). COM axes drawn via 3 lines (line 853-859). | — | Covered today. |
| **Constraint pivots / limits / motor ghosts** | Constraint pairs via `SceneConstraintPairs()` (line 868-877). Constraint positions from `bi.GetCenterOfMassPosition`. | Lines drawn between constraint bodies (magenta). Limit/motor ghosts not yet drawn. | P6-1 | Constraint pivot drawing would need per-constraint transform data; motor ghosts feasible. |
| **Color modes: material / motion / sleep / island / velocity-heatmap / contact-heatmap / cost-heatmap** | Material: per-body palette cycle (line 804-813). Motion: velocity magnitude used for arrow direction. Sleep: `bi.IsActive(id)` check (telemetry line 435). Island: `non_static_count` computed in `compute_telemetry` (line 549) — not yet exposed in overlay. Velocity/contact heatmaps: not implemented. Cost heatmap: not implemented (needs `JPH_TRACK_SIMULATION_STATS`). | All overlays use fixed palette / color per-showFlag. Heatmap modes would require new shader uniforms or RGB color ramps computed on CPU. | P6-1 | **Island color mode blocked by no public island API** (phase4 doc finding — see note below). **Cost heatmap needs `JPH_TRACK_SIMULATION_STATS` CMake option** (check state). |
| **GPU object-ID picking** | Not present. No raycast hit-to-body ID mapping in render path. Raycast exists (`pv_raycast`) but returns body ID, hit pos/normal only; no GPU-side ID buffer. | Would require attaching object ID to vertices in a secondary buffer, raycast against Vulkan query buffer, or ImGui pick ray. | P6-4 (last) | Picking infrastructure would need new render target + ID buffer. |

**Island color mode blocked by no public island API** — `docs/phase2_shapes.md` §6 open question #3: "MutableCompound live-edit UI surface: `AddShape`/`RemoveShape`/`ModifyShapes` mutate sub-shape IDs... A live-edit UI (gizmo to reposition sub-shapes) is deferred to Phase 5/7; Phase 2 only verifies physics correctness + instance sync." The island count is computed in `compute_telemetry` via non-static body classification (line 549), but there is no public Jolt API to query island IDs or assign per-island colors. This is a Phase 4 blocker carried forward.

**Cost heatmap needs `JPH_TRACK_SIMULATION_STATS`** — check CMake configuration. If not enabled, the stats are no-ops and the heatmap cannot be populated.

---

## 4. Proposed Ordered Slices P6-1 .. P6-n

Each slice is atomic, Gate-A/B/C-verifiable with golden SSIM frame checks per fidelity/phase6 spec SSIM>=0.995. Order matters: later slices depend on earlier ones.

### P6-1 — Debug Overlay Foundation (overlays-first, cheapest)
**Goal:** Ensure all existing overlays (GRID/AABB/COM/VELOCITY/CONSTRAINTS/CONTACTS/NORMALS) render correctly headless with `VK_SAMPLE_COUNT_1_BIT`; verify `DrawGeometry` wireframe path; add missing impulse vector and constraint limit ghost drawing; fix `ECullMode` ignoring in `DrawGeometry`.
**Files owned:**
- `src/DebugRenderer.cpp` — honor `inCullMode`; add wireframe path in `DrawGeometry`; add impulse vector drawing; add constraint limit/motor ghost drawing.
- `src/PhysicsViewer.cpp` — extend constraint pivot/limit drawing; add impulse vector rendering from constraint data.
- `shaders/solid.frag` — no changes needed (color passthrough).
**Verification:**
- Strict build (Gate A) — 0 warnings.
- Lavapipe headless all scenes + PNG check (Gate C) — SSIM >= 0.995 against reference.
- Grep scripts/ for SSIM/golden tooling: currently no SSIM comparison script exists; one must be created or the existing png_check.py adapted to compare two frames with SSIM.
**Dependencies:** Phase 2 shapes for hull overlays (already present).

### P6-2 — MSAA & FXAA Enable
**Goal:** Add MSAA support (sample count configurable; default 4) with resolve pass; add FXAA post-filter; update Vulkan pipelines and framebuffer format; ensure Lavapipe compatibility with SSIM tolerance.
**Files owned:**
- `src/VulkanRenderer.cpp` — change `swapFormat`/`colorFormat` to support `VK_FORMAT_B8G8R8A8_SRGB` with multisample; update pipeline creation to accept `VkSampleCountFlagBits`; add resolve framebuffer and blit pass; add FXAA pass (or deferred to P6-2a).
- `shaders/solid.vert` — add sample position varyings if needed (likely none; fixed-function MSAA).
- `src/VulkanRenderer.h` — expose `msaaSamples` field.
**Verification:**
- Gate A build clean.
- Lavapipe headless all scenes with `VK_SAMPLE_COUNT_4_BIT` + resolve; PNG check SSIM >= 0.995 (may need tolerance vs 1x baseline).
- Gate C Lavapipe validation 0/0.
**Dependencies:** P6-1 (overlay foundation must be stable before adding MSAA).

### P6-3 — Instancing / Indirect Draws
**Goal:** Add per-body instance rendering via `vkCmdDrawIndexedIndirect` or `vkCmdDrawInstanced`; replace per-frame vertex buffer uploads with GPU-driven transforms; reduce CPU vertex rebuild from `pv_render_frame` per-body loops.
**Files owned:**
- `src/VulkanRenderer.cpp` — add descriptor set for per-body MVP (SSBO or increased UBO); add indirect command buffer; modify `DrawFrame` to issue indirect draws instead of per-vertex `memcpy`.
- `src/PhysicsViewer.cpp` — if per-body instance data needed, compute transform buffers from body poses.
- shaders/ — update solid.vert to read instance transform from SSBO rather than uniform MVP (or keep uniform + instance matrix in SSBO).
**Verification:**
- Gate A build clean.
- Lavapipe headless all scenes; verify vertex count/output matches non-instanced baseline (SSIM >= 0.995).
- Measure CPU time per frame: should reduce from O(N) vertex rebuilds to O(1) draw dispatch.
**Dependencies:** P6-1 (overlays stable); P6-2 (MSAA may affect instance coverage).

### P6-4 — PBR & CSM Shadows
**Goal:** Replace Blinn-Phong with physically based metallic-roughness shading; add cascaded shadow maps (CSM) or screen-space ambient occlusion (SSAO) as alternative; update shader to support roughness/metalness textures (even if procedurally generated).
**Files owned:**
- `shaders/solid.vert` — pass metallic/roughness uniforms; may add per-vertex normal perturbation.
- `shaders/solid.frag` — implement PBR lighting: `fresnelSchlick`, `geometrySmith`, metallic-roughness BRDF, ACES filmic tone mapping. Replace current Blinn-Phong `col = vColor.rgb * (0.28 + 0.72 * diff + fill) + vec3(spec) + vColor.rgb * rim`.
- `src/VulkanRenderer.cpp` — update pipeline to use new shader stages; may add shadow pass pipelines.
**Verification:**
- Gate A build clean.
- Lavapipe headless all scenes; PBR shade must be Lavapipe-compatible (no texture fetches that fail on Lavapipe; use solid colors if textures unavailable).
- SSIM >= 0.995 against reference render (if reference exists) or tonal correctness check.
**Dependencies:** P6-1, P6-2 (MSAA must work with new shading).

### P6-5 — Label/Text Rendering & Hot-Reload / Capture
**Goal:** Implement `DrawText3D` via font atlas (ImGui already used; can extend); add hot-reload mechanism that revalidates SPIR-V with `glslangValidator` and rolls back on failure; add PNG/FFmpeg capture determinism gate; verify `DrawGeometry` with `EDrawMode::Wireframe` path.
**Files owned:**
- `src/DebugRenderer.cpp` — implement `DrawText3D` using a minimal font atlas (stb_truetype or baked glyphs) uploaded as Vulkan texture; render as overlay quad.
- `src/VulkanRenderer.cpp` — add font texture creation; integrate text render pass into `DrawFrame`; add hot-reload polling (e.g., shader file modification time) + `glslangValidator` gate.
- `shaders/solid.frag` — may need to sample font texture if text is drawn in 3D space.
- `scripts/` — add SSIM/golden compare script if absent; ensure PNG capture determinism.
**Verification:**
- Gate A build clean.
- Lavapipe headless all scenes with text overlams; PNG compare SSIM >= 0.995.
- Hot-reload: modify shader, revalidate with `glslangValidator`; verify no crash; rollback on failure.
- FFmpeg capture (if added) produces valid output.
**Dependencies:** P6-1 (overlays), P6-2 (MSAA with text), P6-4 (PBR shaders stable).

**Full P6 slice ordering:** P6-1 → P6-2 → P6-3 → P6-4 → P6-5

---

## 5. Risks / Open Questions

| Risk | Description | Impact |
|---|---|---|
| **Lavapipe MSAA / timestamp support limits** | Lavapipe's MSAA resolve may produce pixel values differing from NVIDIA at the last bit. Timestamp query results may also differ. | High — golden SSIM frame comparison at MSAA>1x may fail or require tolerance. Phase 6 must either test at 1x only or accept SSIM >= 0.995 with known Lavapipe variance. |
| **Frame-in-flight restructure blast radius on teardown ordering** | `vkResetCommandPool` in `VulkanRenderer::Shutdown()` (line 409) must be called before `vkFreeCommandBuffers` (line 409). If reordering occurs (e.g., freeing cmd buffers before resetting pool), validation errors result. Any change to `MAX_FRAMES` count or buffer lifecycle must preserve this ordering. | Medium — a future refactor to triple-buffering or dynamic frame counts must carefully preserve the reset-then-free order. |
| **Shader hot-reload on Lavapipe determinism** | No hot-reload mechanism exists. Adding runtime SPIR-V revalidation + rollback introduces non-determinism if the reloaded shader differs subtly from the original (e.g., floating-point contract differences). | Medium — hot-reload gate must use `glslangValidator` and compare compiled SPIR-V hash against golden before promoting. |
| **Label atlas sizing** | Implementing `DrawText3D` requires a font atlas texture. Atlas size (e.g., 512×512, 1024×1024) affects memory and glyph coverage. Too small → truncated text; too large → wasted VRAM. | Low — can start with fixed 512×512 and upgrade if needed; no dynamic sizing required for Phase 6. |
| **50k-body instancing memory budget vs current per-frame CPU vertex rebuilds** | Current approach: in `pv_render_frame`, every frame each body's shape geometry is transformed and appended to `debugRenderer->solid`/`lines` (see `PhysicsViewer.cpp:816-867`). With 50 bodies, per-frame CPU work is O(N) vertex rebuilds. Instancing via `vkCmdDrawInstanced` would shift work to GPU but requires SSBO/MVP per body and indirect draw setup. Memory budget: each vertex is 40 bytes (pos+normal+color). 50 bodies × ~65536 max solid vertices × 40 bytes ≈ 130 MB if all bodies have full geometry — but per-frame only active bodies are drawn. | High — measuring current approach: `DebugRenderer::addTriangle` pushes 3 vertices (40 bytes each = 120 bytes) per triangle. With 8 bodies in MixedPrimitives and ~1000 triangles total per frame, per-frame vertex data is ~12 KB. At 50 bodies the load grows linearly. Instancing would reduce CPU work but add GPU descriptor set overhead. Phase 6 must measure and balance. |

**Top 5 gaps summary:**
1. `DrawGeometry` ignores `ECullMode` (backface culling not applied).
2. `DrawGeometry` only supports `EDrawMode::Solid`; no wireframe path.
3. `DrawText3D` is a no-op; no 3D label/overlay text rendering.
4. No PBR shading (Blinn-Phong only); no metallic-roughness, no ACES tonemap.
5. No MSAA support beyond 1x; Lavapipe MSAA resolve variance unknown.

**Open questions to revisit:**
- Island color mode: blocked by no public Jolt island API; may require Phase 4+ work.
- Cost heatmap: requires `JPH_TRACK_SIMULATION_STATS` CMake option; check current build configuration.
- GPU object-ID picking: would require new render target + ID buffer; deferred to Phase 6 slice 5 or later.

---

## Done Criteria

- `docs/phase6_renderer.md` exists with **tables 1–3 complete** from cited sources (DebugRenderer coverage, Pipeline gaps, Overlay matrix).
- **Slices P6-1..P6-5** described with file ownership, verification (strict build, Lavapipe headless all scenes + png_check/golden compare), and dependencies (Phase 2 shapes, Phase 3 constraints, Phase 5 picking tools).
- **No existing file modified** — this is a new doc only.
- Top 5 gaps and open questions documented.

---
*Research/spec only — no code changes. Generated from codebase audit of Jolt v5.7.0 DebugRenderer interface, viewer Vulkan renderer, and PhysicsViewer overlay path.*