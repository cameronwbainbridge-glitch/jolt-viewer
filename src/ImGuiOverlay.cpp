#include "PhysicsViewer/ImGuiOverlay.h"
#include "PhysicsViewer/PhysicsViewer.h"
#include "PhysicsViewer/Scenes.h"

#include <cstdio>
#include <cstring>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_vulkan.h>

extern "C" int pv_vk_bridge_get(VkInstance* inst, VkPhysicalDevice* phys, VkDevice* dev,
                                VkQueue* queue, uint32_t* family, uint32_t* width,
                                uint32_t* height, uint32_t* imageCount);

ImGuiOverlay::ImGuiOverlay() {}

ImGuiOverlay::~ImGuiOverlay() { Shutdown(); }

bool ImGuiOverlay::Init(GLFWwindow *window, VkDevice device, VkRenderPass renderPass,
                       VkSampleCountFlagBits msaaSamples, uint32_t swapchainImageCount) {
    m_window = window;
    m_device = device;
    m_renderPass = renderPass;
    m_msaaSamples = msaaSamples;
    m_swapchainImageCount = swapchainImageCount;

    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();

    if (m_window) {
        if (!ImGui_ImplGlfw_InitForVulkan(m_window, true)) {
            return false;
        }
    }

    VkInstance inst = VK_NULL_HANDLE;
    VkPhysicalDevice phys = VK_NULL_HANDLE;
    VkDevice dev = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
    uint32_t family = 0;
    uint32_t w = 0, h = 0, imgCount = m_swapchainImageCount;
    if (!pv_vk_bridge_get(&inst, &phys, &dev, &queue, &family, &w, &h, &imgCount)) {
        return false;
    }
    if (dev != VK_NULL_HANDLE) m_device = dev;

    ImGui_ImplVulkan_InitInfo info{};
    info.Instance = inst;
    info.PhysicalDevice = phys;
    info.Device = m_device;
    info.QueueFamily = family;
    info.Queue = queue;
    info.DescriptorPoolSize = 64; // internal descriptor pool (ImGui asserts >= 8)
    info.MinImageCount = 2;
    info.ImageCount = (imgCount >= 2) ? imgCount : 2;
    info.PipelineInfoMain.RenderPass = m_renderPass;
    info.PipelineInfoMain.Subpass = 0;
    info.PipelineInfoMain.MSAASamples = (m_msaaSamples != 0) ? m_msaaSamples : VK_SAMPLE_COUNT_1_BIT;
    info.UseDynamicRendering = false;
    info.PipelineCache = VK_NULL_HANDLE;
    info.CheckVkResultFn = [](VkResult err) {
        if (err != VK_SUCCESS) std::fprintf(stderr, "ImGui Vulkan error: %d\n", static_cast<int>(err));
    };

    if (!ImGui_ImplVulkan_Init(&info)) {
        return false;
    }

    m_initialized = true;
    return true;
}

void ImGuiOverlay::Shutdown() {
    if (!m_initialized) return;
    ImGui_ImplVulkan_Shutdown();
    if (m_window) ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    m_initialized = false;
    m_device = VK_NULL_HANDLE;
}

void ImGuiOverlay::NewFrame() {
    if (!m_initialized) return;
    ImGui_ImplVulkan_NewFrame();
    if (m_window) {
        ImGui_ImplGlfw_NewFrame();
    } else {
        VkInstance inst = VK_NULL_HANDLE;
        VkPhysicalDevice phys = VK_NULL_HANDLE;
        VkDevice dev = VK_NULL_HANDLE;
        VkQueue queue = VK_NULL_HANDLE;
        uint32_t family = 0;
        uint32_t w = 0, h = 0, imgCount = 0;
        pv_vk_bridge_get(&inst, &phys, &dev, &queue, &family, &w, &h, &imgCount);
        ImGuiIO &io = ImGui::GetIO();
        if (w > 0 && h > 0) io.DisplaySize = ImVec2(static_cast<float>(w), static_cast<float>(h));
        io.DeltaTime = 1.0f / 60.0f;
    }
    ImGui::NewFrame();
}

void ImGuiOverlay::Render(ImDrawData *) {}

void ImGuiOverlay::BuildUI(float stepTimeMs, float renderTimeMs, float fps,
                          uint32_t activeBodies, uint32_t sleepingBodies) {
    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
    ImGui::Begin("Jolt Viewer", nullptr, ImGuiWindowFlags_AlwaysAutoResize);
    if (ImGui::Button(playPause ? "Play" : "Pause")) playPause = !playPause;
    ImGui::SameLine();
    if (ImGui::Button("Step")) stepRequested = true;
    ImGui::SameLine();
    if (ImGui::Button("Reset")) resetRequested = true;
    ImGui::SameLine();
    if (ImGui::Button("Quit")) quitRequested = true;

    ImGui::SliderFloat("Speed", &timeScale, 0.0f, 4.0f);
    ImGui::Text("speed: %.2f", timeScale);

    const PVSceneInfo *infos = SceneInfos();
    uint32_t n = SceneInfoCount();
    const char *items[8] = {};
    for (uint32_t i = 0; i < n && i < 8; ++i) items[i] = infos[i].name;
    if (ImGui::Combo("Scene", &sceneIndex, items, static_cast<int>(n))) {}

    static const struct { const char *name; uint32_t bit; } table[] = {
        {"Solid", SOLID}, {"Wireframe", WIREFRAME}, {"AABB", AABB}, {"COM", COM},
        {"Velocity", VELOCITY}, {"Contacts", CONTACTS}, {"Normals", NORMALS},
        {"Constraints", CONSTRAINTS}, {"SoftBody", SOFTBODY}, {"Grid", GRID}
    };
    for (auto &e : table) {
        bool v = (showFlags & e.bit) != 0;
        if (ImGui::Checkbox(e.name, &v)) {
            if (v) showFlags |= e.bit; else showFlags &= ~e.bit;
        }
    }

    if (showStats) {
        ImGui::Text("FPS %.1f", fps);
        ImGui::Text("step %.2f ms  render %.2f ms", stepTimeMs, renderTimeMs);
        ImGui::Text("active %u  sleeping %u", activeBodies, sleepingBodies);
    }
    ImGui::Checkbox("Show Stats", &showStats);
    ImGui::Checkbox("Show Controls", &showControls);
    ImGui::Checkbox("Demo Window", &showDemoWindow);
    if (showDemoWindow) ImGui::ShowDemoWindow(&showDemoWindow);

    ImGui::End();
}