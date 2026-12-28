#ifndef PV_VULKAN_RENDERER_H
#define PV_VULKAN_RENDERER_H

/*
 * VulkanRenderer: owns the Vulkan instance, physical/logical device, swapchain,
 * render pass, pipelines, command buffers and frame resources, and drives the
 * per-frame rendering of the Jolt scene plus the ImGui overlay.
 */

#include <vulkan/vulkan.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

#include <cstdint>
#include <vector>

#include "RenderTypes.h"

class VulkanRenderer {
public:
    VulkanRenderer();
    ~VulkanRenderer();

    VulkanRenderer(const VulkanRenderer &) = delete;
    VulkanRenderer &operator=(const VulkanRenderer &) = delete;

    /* Initialize. headless=true uses an offscreen framebuffer path. */
    bool Init(GLFWwindow *window, bool headless, int width, int height);
    void Shutdown();

    /* Single-call per-frame entry: acquires, records, submits, presents.
     * geometry may be nullptr. imguiDrawData is `const ImDrawData*` passed
     * as void* to avoid including imgui.h in this header; may be nullptr. */
    bool DrawFrame(const pv::FrameGeometry *geometry, const void *imguiDrawData);

    /* Recreate swapchain / offscreen targets after a resize. Calls
     * vkDeviceWaitIdle; safe when headless. */
    bool Resize(int width, int height);

    /* Capture the LAST DRAWN frame to a PNG file (RGBA/BGRA via stb). */
    void DumpPNG(const char *path);

    /* Recreate the swapchain after a surface change. */
    void RecreateSwapchain();

    /* Accessors. */
    VkInstance instance() const { return m_instance; }
    VkPhysicalDevice physicalDevice() const { return m_physicalDevice; }
    VkDevice device() const { return m_device; }
    VkQueue queue() const { return m_queue; }
    uint32_t queueFamily() const { return m_queueFamilyIndex; }
    VkCommandPool commandPool() const { return m_commandPool; }
    VkSwapchainKHR swapchain() const { return m_swapchain; }
    VkRenderPass renderPass() const { return m_renderPass; }
    VkExtent2D extent() const { return m_extent; }

    bool isHeadless() const { return m_headless; }
    int width() const { return m_width; }
    int height() const { return m_height; }

private:
    bool m_headless = false;
    int m_width = 0;
    int m_height = 0;

    VkInstance m_instance = VK_NULL_HANDLE;
    VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
    VkDevice m_device = VK_NULL_HANDLE;
    VkQueue m_queue = VK_NULL_HANDLE;
    uint32_t m_queueFamilyIndex = 0;

    VkSwapchainKHR m_swapchain = VK_NULL_HANDLE;
    VkRenderPass m_renderPass = VK_NULL_HANDLE;
    VkPipeline m_pipeline = VK_NULL_HANDLE;
    VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
    VkDescriptorSetLayout m_descriptorSetLayout = VK_NULL_HANDLE;
    VkCommandPool m_commandPool = VK_NULL_HANDLE;
    VkFramebuffer m_framebuffer = VK_NULL_HANDLE;
    VkImageView m_depthView = VK_NULL_HANDLE;

    VkExtent2D m_extent = {0, 0};
    VkFormat m_swapchainFormat = VK_FORMAT_B8G8R8A8_SRGB;
    VkSampleCountFlagBits m_msaaSamples = VK_SAMPLE_COUNT_1_BIT;

    std::vector<VkFramebuffer> m_swapchainFramebuffers;
    std::vector<VkCommandBuffer> m_commandBuffers;
    std::vector<VkImageView> m_swapchainImageViews;
    uint32_t m_currentFrame = 0;
};

#endif /* PV_VULKAN_RENDERER_H */