# Vulkan Probe Report (headless, offscreen)

## Environment
- Vulkan instance API: 1.3.275 (vulkaninfo)
- Lavapipe ICD: /usr/share/vulkan/icd.d/lvp_icd.json (force via VK_ICD_FILENAMES)
- Lavapipe: llvmpipe (LLVM 20.1.2), apiVersion 1.4.318, deviceType CPU, driver 25.2.8 (Mesa)
- Default (no env var) first device = Intel UHD 630 (integrated GPU), apiVersion 1.4.318
- DISPLAY=:0; Xvfb installed at /usr/bin/Xvfb (not started). VK_EXT_headless_surface is an instance ext (not device).

## Validation layer
- VK_LAYER_KHRONOS_validation: present after install (vulkan-validationlayers 1.3.275).
- Location: /usr/share/vulkan/explicit_layer.d/VkLayer_khronos_validation.json
- Usable with VK_EXT_debug_utils (instance ext) messenger callback; with PV_VALIDATE=1 probe ran with only benign "Copying old device" messages (no validation errors). Silent aside from those.

## Device features (lavapipe)
- VK_KHR_dynamic_rendering: Y
- VK_KHR_synchronization2: Y
- VK_KHR_depth_stencil_resolve: Y
- VK_EXT_extended_dynamic_state: Y
- VK_EXT_extended_dynamic_state2: Y
- VK_KHR_driver_properties: Y (VkPhysicalDeviceDriverProperties works via properties2)
- VK_KHR_portability_subset: N (not needed)
- VK_KHR_portability_enumeration: instance ext available but unnecessary

## Probe result
- Program: /tmp/opencode/vk_probe/probe.cpp (scratch, not part of build)
- Compiled: g++ -std=c++20 probe.cpp -lvulkan -o probe
- Clear (1.0,0.5,0.25,1.0) -> firstPixel = 255 128 64 255 (PROBE OK)
- Offscreen path (VkImage color attachment + render pass clear + vkCmdCopyImageToBuffer) works headless with no surface/swapchain.

## Pitfalls
- Without VK_ICD_FILENAMES, enumerates Intel GPU first; force lavapipe for CI/headless determinism.
- VkSurfaceKHR/window not required for offscreen rendering; no display needed for this path.
- Validation layer needs explicit enable (instance layer + VK_EXT_debug_utils); not auto-on.

## Recommended renderer settings
- Target Vulkan 1.3 (lavapipe supports 1.4.318; dynamic rendering + sync2 available).
- Use dynamic rendering (VK_KHR_dynamic_rendering) instead of VkRenderPass objects where convenient; traditional render passes also work.
- Enable VK_KHR_synchronization2 for modern barriers.
- Force VK_ICD_FILENAMES in headless/CI; otherwise may pick discrete/integrated GPU.
- Keep validation optional via PV_VALIDATE-style env.