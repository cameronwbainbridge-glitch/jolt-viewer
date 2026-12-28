# GLFW + Vulkan windowed-mode probe

Machine: headless Linux, DISPLAY=:0 reachable (Xorg), Xvfb installed.
Intel UHD 630 + llvmpipe visible to Vulkan.

## Findings

- DISPLAY=:0 (real Xorg): probe window created, Intel UHD 630 selected, surface + swapchain OK.
  Swapchain: minImageCount=3, maxImageCount=0 (unlimited), formats B8G8R8A8_UNORM(44)/B8G8R8A8_SRGB(50), present modes FIFO/MAILBOX/IMMEDIATE/RELAXED.
- Xvfb (default): window created but Intel has no DRI3 -> no present-capable queue -> fail. Intel unusable under Xvfb.
- Xvfb + VK_ICD_FILENAMES=lvp_icd.json: lavapipe works (minImageCount=3, maxImageCount=0, 640x480).

## Recommended invocation

Use lavapipe under Xvfb for headless CI:
  VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/lvp_icd.json xvfb-run -a ./viewer --frames 60

Or real DISPLAY=:0 with Intel for GPU testing.

## Pitfalls for VulkanRenderer

- Prefer VK_FORMAT_B8G8R8A8_SRGB (50) if available; fallback UNORM (44).
- maxImageCount=0 means unlimited; clamp with min+1.
- FIFO present mode always available; mailbox may not be under lavapipe? Here all 4 modes present.
- Under Xvfb without lavapipe, Intel surface creation fails (no DRI3).
- glfwCreateWindowSurface needs a real X display; use xvfb-run.