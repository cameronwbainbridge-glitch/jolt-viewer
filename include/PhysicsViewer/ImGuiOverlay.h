#ifndef PV_IMGUI_OVERLAY_H
#define PV_IMGUI_OVERLAY_H

/*
 * ImGuiOverlay: owns ImGui context state and the per-frame UI (play/pause,
 * time scale, show flags, scene selector, stats).
 */

#include <cstdint>

#include <GLFW/glfw3.h>
#include <vulkan/vulkan.h>

#include <imgui.h>

class ImGuiOverlay {
public:
    ImGuiOverlay();
    ~ImGuiOverlay();

    ImGuiOverlay(const ImGuiOverlay &) = delete;
    ImGuiOverlay &operator=(const ImGuiOverlay &) = delete;

    /* Init with the window and device (render pass / msaa / image count
     * are optional extras for the Vulkan backend). */
    bool Init(GLFWwindow *window,
              VkDevice device,
              VkRenderPass renderPass = VK_NULL_HANDLE,
              VkSampleCountFlagBits msaaSamples = VK_SAMPLE_COUNT_1_BIT,
              uint32_t swapchainImageCount = 2);
    void Shutdown();

    /* Per-frame entry points. */
    void NewFrame();
    void Render(ImDrawData *drawData);

    /* Build the per-frame UI panels. */
    void BuildUI(float stepTimeMs, float renderTimeMs, float fps,
                 uint32_t activeBodies, uint32_t sleepingBodies);

    /* UI state (public for access by other modules). */
    bool playPause = false;
    float timeScale = 1.0f;
    uint32_t showFlags = 0;
    int sceneIndex = 0;
    bool showDemoWindow = false;
    bool headless = false;
    bool showStats = true;
    bool showControls = true;
    bool quitRequested = false;
    bool resetRequested = false;
    bool stepRequested = false;

private:
    GLFWwindow *m_window = nullptr;
    VkDevice m_device = VK_NULL_HANDLE;
    VkRenderPass m_renderPass = VK_NULL_HANDLE;
    VkSampleCountFlagBits m_msaaSamples = VK_SAMPLE_COUNT_1_BIT;
    uint32_t m_swapchainImageCount = 2;
    bool m_initialized = false;
};

#endif /* PV_IMGUI_OVERLAY_H */
