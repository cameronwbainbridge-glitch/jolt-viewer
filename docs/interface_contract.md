# Interface Contract (frozen headers)

## Header map
- RenderTypes.h: `pv::Vertex` (28B), `pv::FrameGeometry` (geometry ptrs/counts, view/proj column-major float[16], flags, size, time).
- VulkanRenderer.h: `Init(window, headless, w, h)`, `Shutdown`, `DrawFrame(geometry, imguiDrawData)`, `Resize`, `DumpPNG`, `RecreateSwapchain`, accessors incl. queueFamily/commandPool.
- PhysicsViewer.h (C ABI): existing pv_* + new graphics: pv_init_graphics, pv_shutdown_graphics, pv_render_frame, pv_dump_png, pv_resize, pv_window_should_close, pv_window_poll_events, pv_last_error.
- PhysicsViewer.hpp: RAII wrapper incl. new graphics methods + loadSceneByName.
- DebugRenderer.h: Jolt subclass + solid/lines vectors, clear/addLine/addTriangle/addAABB/addArrow, record gates. Jolt may call from job threads; use single-threaded JobSystem (no mutex).
- Scenes.h: SceneId, SceneName, SceneConfig, PVSceneInfo, PVConstraintPair, SceneInfos/Count, BuildScene, SceneConstraintPairs. Scene names exact: MixedPrimitives, BoxStack, CompoundHull, Constraints, MeshHeightfield, SoftBody.
- Camera.h: orbit/fly/focus/zoom/view/proj. ImGuiOverlay.h: Init/Shutdown/NewFrame/Render/BuildUI + showStats/showControls/quitRequested/resetRequested/stepRequested.

## Memory ownership
DebugRenderer::solid/lines valid until next step/clear. FrameGeometry holds non-owning pointers into them.

## Flow
headless: pv_create -> pv_load_scene -> pv_init_graphics(1,w,h) -> loop [pv_step, pv_render_frame] -> pv_dump_png -> pv_shutdown_graphics -> pv_destroy.
windowed: same with headless=0, poll events, render until pv_window_should_close.

## Worker ownership
A: src/VulkanRenderer.cpp (stb_image_write.h with STB_IMAGE_WRITE_IMPLEMENTATION defined in this cpp).
B: src/DebugRenderer.cpp + src/Scenes.cpp.
C: src/PhysicsViewer.cpp (central; large).
D: src/Camera.cpp + src/ImGuiOverlay.cpp + src/main.cpp.

## Syntax check
All headers pass standalone except JoltFallback.h (pre-existing fallback) with absolute include paths.