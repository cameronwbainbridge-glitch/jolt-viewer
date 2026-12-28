# Implementation Plan — jolt_viewer

## 1. Per-file ownership

| File | Implements | Holds state | Deps | Key functions |
|---|---|---|---|---|
| `src/PhysicsViewer.cpp` | `PVViewer` struct + C ABI (PhysicsViewer.h) | PVViewer (paused, timeScale, showFlags, bodyCount, PhysicsSystem, Scene, renderer, debug renderer, camera) | Jolt, Scenes, Camera, DebugRenderer, VulkanRenderer, ImGuiOverlay | `pv_create`, `pv_destroy`, `pv_load_scene`, `pv_step`, `pv_get_stats`, `pv_raycast`, `pv_apply_impulse`, `pv_camera_*`, `pv_dump_png` (new) |
| `src/Scenes.cpp` | `SceneName`, scene builders | none | Jolt | `SceneName`, `BuildScene(SceneId)` helper (new) |
| `src/Camera.cpp` | `Camera` (Camera.h) | orbit/free-fly params | glm | `Update`, `Orbit`, `FreeFly`, `Focus`, `ViewMatrix`, `ProjectionMatrix` |
| `src/DebugRenderer.cpp` | `pv::DebugRenderer` | CPU line/tri buffers, flags, mutex | Jolt, JoltFallback | `DrawLine`, `DrawTriangle`, `CreateTriangleBatch`, `Drain` (new) |
| `src/VulkanRenderer.cpp` | `VulkanRenderer` | instance/device/swapchain/pipelines/offscreen target | Vulkan, GLFW, stb | `Init`, `Begin/Render/EndFrame`, `DumpPNG`, `RecreateSwapchain`, `Shutdown` |
| `src/ImGuiOverlay.cpp` | `ImGuiOverlay` | ImGui context, window/device handles | ImGui, GLFW, Vulkan | `Init`, `NewFrame`, `BuildUI`, `Render`, `Shutdown` |
| `src/main.cpp` | CLI entry | parsed args | all above | `main`, `printHelp` |

## 2. C ABI (PhysicsViewer.h)

pv_create: allocate PVViewer, init Jolt Foundation/PhysicsSystem, debug renderer, camera default; return handle (null on failure). pv_destroy: reverse order, delete. pv_load_scene(name): match pv_scene_name strings, build scene, reset stats, return 1 ok/0 fail. pv_scene_count/pv_scene_name: 6 scenes (MixedPrimitives…SoftBody). pv_reset: clear bodies, rebuild current scene. pv_set/get_time_scale, pv_step(dt): if !paused, PhysicsSystem.Update(dt*timeScale), collect stats, drain debug renderer into renderer. pv_set/get_paused. pv_get_body_count, pv_get_body_snapshots: fill PVBodySnapshot from body interface. pv_get_stats: fill PVStats. pv_set/get_show_flags. pv_camera_*: delegate to Camera. pv_raycast: world ray vs broadphase, return 1 + hit. pv_apply_impulse: BodyInterface.AddImpulse.

Gaps (header owned by header owner, propose):
- `void pv_dump_png(PVViewer*, const char* path, int w, int h)` for headless PNG entry point.
- `void pv_resize(PVViewer*, int w, int h)` for resize.
- `int pv_init_renderer(PVViewer*, int headless, int w, int h)` or renderer owned by viewer internally.
- `uint32_t pv_list_scenes` already covered by count/name. Add `int pv_set_scene_index`.
- `pv_get_last_error` optional.

## 3. VulkanRenderer contract

Pipelines: solid (filled triangles, depth test), wireframe (line topology or polygon mode line), grid (lines), imgui (Vulkan backend). Vertex formats per shaders: solid.vert {vec3 pos, vec3 normal, vec3 color?} — inspect; wireframe.vert {vec3 pos, vec4 color}; grid.vert {vec3 pos}. Descriptor layouts: MVP UBO (set 0 binding 0), texture (none needed). Per-frame ring: MAX_FRAMES_IN_FLIGHT=2, pre-allocated command buffers, sync primitives, UBOs mapped persistently. Offscreen: when headless, create VkImage (R8G8B8A8_SRGB) + depth + framebuffer; after render, vkCmdCopyImageToBuffer to host-visible buffer, write PNG via third_party/stb_image_write.h (available). Validation layers in Debug (VK_LAYER_KHRONOS_validation) + debug messenger. Resize: recreate swapchain + image views + framebuffers + offscreen targets; wait idle. Shutdown order: wait device idle → destroy framebuffers/images/views → pipelines/layouts → command pool → swapchain → surface → device → instance.

GLFW: window creation only in windowed mode (Init(window,...)); headless path creates no window/surface; use offscreen framebuffer only.

## 4. DebugRenderer contract

Subclass JPH::DebugRenderer. Override DrawLine/DrawTriangle/CreateTriangleBatch(x2)/DrawGeometry/DrawText3D. Capture into CPU vectors: lines {p0,p1,color}, triangles {v0,v1,v2,color,normal?}, text entries. Jolt may call from job threads → protect with std::mutex (or use single-threaded JobSystem). Max buffer 1<<20 vertices; grow by 2x until cap, then drop with counter. Drain() returns snapshot and clears under lock; PhysicsViewer calls after PhysicsSystem.Update. Flags gate which Draw* get recorded (m_flags).

## 5. ImGuiOverlay contract

Widgets: play/pause checkbox, time scale slider, show-flags checkboxes (SOLID…GRID), scene combo (sceneIndex), demo window toggle. Stats panel: FPS, frame time, active/sleeping bodies, broadphase pairs, contacts, step/render ms. Pull stats via BuildUI(args). playPause/timeScale/showFlags/sceneIndex public. headless=true disables window input. Init with device/renderPass. NewFrame begins ImGui frame + GLFW (if window). Render submits draw data to Vulkan backend.

## 6. Camera contract

Orbit: yaw/pitch around target, distance; FreeFly: WASD + mouse delta moves position; Focus(target,distance) sets target and recomputes; Zoom adjusts distance. ViewMatrix = lookAt(position,target,up); ProjectionMatrix(aspect) = perspective(fov,aspect,near,far). Matrices returned glm::mat4 (PVMat44 is row/col? store m[column-major] = glm). F focuses selected body: viewer sets camera target to body position.

## 7. main.cpp / headless CLI

Flags: --headless --frames N --dump-png PATH --scene NAME --width W --height H --list-scenes --help. Order headless: parse → create viewer → load scene → init renderer headless(w,h) → for i in frames: step → render → if dumpPng and i==frames-1 DumpPNG → print stats → shutdown → exit 0. --list-scenes prints names + indices, exit 0. Exit codes: 0 ok, 1 bad args/unknown scene, 2 init failure, 3 render failure. Width/height defaults 1280x720.

## 8. Dependency graph

Freeze headers first (PhysicsViewer.h, VulkanRenderer.h, DebugRenderer.h, ImGuiOverlay.h, Camera.h, Scenes.h). Then parallel: Camera.cpp, Scenes.cpp, DebugRenderer.cpp, ImGuiOverlay.cpp (depend only headers). VulkanRenderer.cpp depends on shaders + stb. PhysicsViewer.cpp depends on all. main.cpp last. Suggested worker split: (A) Camera+Scenes, (B) DebugRenderer, (C) VulkanRenderer, (D) ImGuiOverlay, (E) PhysicsViewer+main.

## 9. Test hooks

- Headless smoke: `./jolt_viewer --headless --frames 1 --dump-png /tmp/frame.png --scene BoxStack`; run scripts/png_check.py to assert non-blank.
- C ABI smoke: small program calling pv_create, pv_load_scene, pv_step x60, pv_get_stats, pv_dump_png (new), pv_destroy.
- Per-module: Camera unit test view/proj non-identity; DebugRenderer records N lines after scene step; VulkanRenderer offscreen image non-zero.