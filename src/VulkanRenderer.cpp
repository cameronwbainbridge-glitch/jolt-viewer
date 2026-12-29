#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include "PhysicsViewer/VulkanRenderer.h"

#include <imgui.h>
#include <imgui_impl_vulkan.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#ifndef PV_SHADER_DIR
#define PV_SHADER_DIR "shaders"
#endif

namespace {
struct Impl {
    // instance/device
    VkInstance instance = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT debugMessenger = VK_NULL_HANDLE;
    VkPhysicalDevice phys = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
    uint32_t queueFamily = 0;
    bool hasDebug = false;
    bool headless = true;
    GLFWwindow* window = nullptr;
    VkSurfaceKHR surface = VK_NULL_HANDLE;

    VkSwapchainKHR swapchain = VK_NULL_HANDLE;
    VkFormat swapFormat = VK_FORMAT_B8G8R8A8_SRGB;
    VkExtent2D extent = {0,0};
    std::vector<VkImage> swapImages;
    std::vector<VkImageView> swapViews;
    std::vector<VkFramebuffer> swapFbs;

    VkFormat colorFormat = VK_FORMAT_B8G8R8A8_UNORM;
    VkFormat depthFormat = VK_FORMAT_D32_SFLOAT;
    VkImage colorImg = VK_NULL_HANDLE;
    VkDeviceMemory colorMem = VK_NULL_HANDLE;
    VkImageView colorView = VK_NULL_HANDLE;
    VkImage depthImg = VK_NULL_HANDLE;
    VkDeviceMemory depthMem = VK_NULL_HANDLE;
    VkImageView depthView = VK_NULL_HANDLE;
    VkFramebuffer framebuffer = VK_NULL_HANDLE;

    VkRenderPass renderPass = VK_NULL_HANDLE;
    VkDescriptorSetLayout descLayout = VK_NULL_HANDLE;
    VkPipelineLayout pipeLayout = VK_NULL_HANDLE;
    VkPipeline solidPipe = VK_NULL_HANDLE;
    VkPipeline linePipe = VK_NULL_HANDLE;

    VkCommandPool cmdPool = VK_NULL_HANDLE;
    static const int MAX_FRAMES = 2;
    std::vector<VkCommandBuffer> cmds;
    std::vector<VkFence> fences;
    std::vector<VkSemaphore> imageAvail;
    std::vector<VkSemaphore> renderFinished;

    // per-frame vertex buffers
    struct Buf { VkBuffer b=VK_NULL_HANDLE; VkDeviceMemory m=VK_NULL_HANDLE; void* ptr=nullptr; VkDeviceSize size=0; };
    std::vector<Buf> solidVB;
    std::vector<Buf> lineVB;
    std::vector<Buf> ubo;
    std::vector<VkDescriptorPool> descPools;
    std::vector<VkDescriptorSet> descSets;

    // staging for readback
    std::vector<Buf> staging;

    std::vector<uint8_t> lastFrame;
    int width=0, height=0;
    uint32_t currentFrame=0;

    // helpers
    uint32_t findMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags props) {
        VkPhysicalDeviceMemoryProperties mp; vkGetPhysicalDeviceMemoryProperties(phys, &mp);
        for (uint32_t i=0;i<mp.memoryTypeCount;i++) if ((typeFilter&(1<<i)) && (mp.memoryTypes[i].propertyFlags&props)==props) return i;
        return 0;
    }
    bool createBuffer(VkDeviceSize sz, VkBufferUsageFlags usage, VkMemoryPropertyFlags props, Buf& out) {
        VkBufferCreateInfo ci{}; ci.sType=VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO; ci.size=sz; ci.usage=usage; ci.sharingMode=VK_SHARING_MODE_EXCLUSIVE;
        if (vkCreateBuffer(device,&ci,nullptr,&out.b)!=VK_SUCCESS) return false;
        VkMemoryRequirements mr; vkGetBufferMemoryRequirements(device,out.b,&mr);
        VkMemoryAllocateInfo ai{}; ai.sType=VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO; ai.allocationSize=mr.size; ai.memoryTypeIndex=findMemoryType(mr.memoryTypeBits,props);
        if (vkAllocateMemory(device,&ai,nullptr,&out.m)!=VK_SUCCESS) return false;
        vkBindBufferMemory(device,out.b,out.m,0);
        out.size=sz;
        if (props & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) {
            vkMapMemory(device,out.m,0,sz,0,&out.ptr);
        }
        return true;
    }
    void destroyBuffer(Buf& b){ if(b.ptr) vkUnmapMemory(device,b.m); if(b.b) vkDestroyBuffer(device,b.b,nullptr); if(b.m) vkFreeMemory(device,b.m,nullptr); b={}; }
    bool createImage(uint32_t w,uint32_t h,VkFormat fmt,VkImageUsageFlags usage,VkImage& img,VkDeviceMemory& mem,VkImageTiling tiling=VK_IMAGE_TILING_OPTIMAL){
        VkImageCreateInfo ci{}; ci.sType=VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO; ci.imageType=VK_IMAGE_TYPE_2D; ci.format=fmt; ci.extent={w,h,1}; ci.mipLevels=1; ci.arrayLayers=1; ci.samples=VK_SAMPLE_COUNT_1_BIT; ci.tiling=tiling; ci.usage=usage; ci.sharingMode=VK_SHARING_MODE_EXCLUSIVE; ci.initialLayout=VK_IMAGE_LAYOUT_UNDEFINED;
        if(vkCreateImage(device,&ci,nullptr,&img)!=VK_SUCCESS) return false;
        VkMemoryRequirements mr; vkGetImageMemoryRequirements(device,img,&mr);
        VkMemoryAllocateInfo ai{}; ai.sType=VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO; ai.allocationSize=mr.size; ai.memoryTypeIndex=findMemoryType(mr.memoryTypeBits,VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if(vkAllocateMemory(device,&ai,nullptr,&mem)!=VK_SUCCESS) return false;
        vkBindImageMemory(device,img,mem,0);
        return true;
    }
};

static std::unordered_map<const VulkanRenderer*, std::unique_ptr<Impl>> g_impls;
static VulkanRenderer* g_active = nullptr;
}

static VKAPI_ATTR VkBool32 VKAPI_CALL debugCallback(VkDebugUtilsMessageSeverityFlagBitsEXT sev, VkDebugUtilsMessageTypeFlagsEXT, const VkDebugUtilsMessengerCallbackDataEXT* data, void*) {
    if (sev & (VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)) {
        std::fprintf(stderr, "VALIDATION: %s\n", data->pMessage);
    }
    return VK_FALSE;
}

VulkanRenderer::VulkanRenderer() {}
VulkanRenderer::~VulkanRenderer() { Shutdown(); }

static std::vector<char> readFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    size_t sz = static_cast<size_t>(f.tellg());
    f.seekg(0);
    std::vector<char> buf(sz);
    f.read(buf.data(), static_cast<std::streamsize>(sz));
    return buf;
}

static VkShaderModule createShaderModule(VkDevice dev, const std::vector<char>& code) {
    if (code.empty()) return VK_NULL_HANDLE;
    VkShaderModuleCreateInfo ci{}; ci.sType=VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO; ci.codeSize=code.size(); ci.pCode=reinterpret_cast<const uint32_t*>(code.data());
    VkShaderModule m; if (vkCreateShaderModule(dev,&ci,nullptr,&m)!=VK_SUCCESS) return VK_NULL_HANDLE;
    return m;
}

bool VulkanRenderer::Init(GLFWwindow* window, bool headless, int width, int height) {
    Shutdown();
    auto impl = std::make_unique<Impl>();
    impl->headless = headless;
    impl->window = window;
    impl->width = width;
    impl->height = height;

    // instance
    VkApplicationInfo app{}; app.sType=VK_STRUCTURE_TYPE_APPLICATION_INFO; app.pApplicationName="jolt_viewer"; app.applicationVersion=VK_MAKE_VERSION(1,0,0); app.pEngineName="jolt_viewer"; app.engineVersion=VK_MAKE_VERSION(1,0,0); app.apiVersion=VK_API_VERSION_1_2;
    std::vector<const char*> exts;
    if (!headless) {
        // glfw extensions
        uint32_t cnt=0; const char** gext = glfwGetRequiredInstanceExtensions(&cnt);
        if (gext) for (uint32_t i=0;i<cnt;i++) exts.push_back(gext[i]);
    }
    const char* valLayer = "VK_LAYER_KHRONOS_validation";
    bool enableVal = false;
#ifdef NDEBUG
    enableVal = false;
#else
    enableVal = true;
#endif
    if (std::getenv("PV_VALIDATE")) enableVal = true;
    std::vector<const char*> layers;
    if (enableVal) {
        // check availability
        uint32_t lcount=0; vkEnumerateInstanceLayerProperties(&lcount,nullptr);
        std::vector<VkLayerProperties> lprops(lcount);
        vkEnumerateInstanceLayerProperties(&lcount,lprops.data());
        bool found=false;
        for (auto& lp: lprops) if (std::strcmp(lp.layerName,valLayer)==0) { found=true; break; }
        if (found) { layers.push_back(valLayer); impl->hasDebug=true; }
        else { std::fprintf(stderr,"Warning: validation layer not found\n"); }
    }
    if (impl->hasDebug) exts.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    VkInstanceCreateInfo ici{}; ici.sType=VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO; ici.pApplicationInfo=&app; ici.enabledExtensionCount=static_cast<uint32_t>(exts.size()); ici.ppEnabledExtensionNames=exts.data(); ici.enabledLayerCount=static_cast<uint32_t>(layers.size()); ici.ppEnabledLayerNames=layers.data();
    if (vkCreateInstance(&ici,nullptr,&impl->instance)!=VK_SUCCESS) { return false; }

    if (impl->hasDebug) {
        VkDebugUtilsMessengerCreateInfoEXT mci{}; mci.sType=VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT; mci.messageSeverity=VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT|VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT; mci.messageType=VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT|VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT|VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT; mci.pfnUserCallback=debugCallback;
        auto fn=reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(impl->instance,"vkCreateDebugUtilsMessengerEXT"));
        if (fn) fn(impl->instance,&mci,nullptr,&impl->debugMessenger);
    }

    // surface
    if (!headless) {
        if (glfwCreateWindowSurface(impl->instance, window, nullptr, &impl->surface)!=VK_SUCCESS) { Shutdown(); return false; }
    }

    // physical device
    uint32_t pcount=0; vkEnumeratePhysicalDevices(impl->instance,&pcount,nullptr);
    std::vector<VkPhysicalDevice> phys(pcount);
    vkEnumeratePhysicalDevices(impl->instance,&pcount,phys.data());
    int forced = -1;
    if (const char* e=std::getenv("PV_DEVICE_INDEX")) forced = std::atoi(e);
    for (size_t i=0;i<phys.size();i++) {
        if (forced>=0 && static_cast<int>(i)!=forced) continue;
        VkPhysicalDeviceProperties props; vkGetPhysicalDeviceProperties(phys[i],&props);
        uint32_t qfCount=0; vkGetPhysicalDeviceQueueFamilyProperties(phys[i],&qfCount,nullptr);
        std::vector<VkQueueFamilyProperties> qfs(qfCount);
        vkGetPhysicalDeviceQueueFamilyProperties(phys[i],&qfCount,qfs.data());
        int gfx=-1, pres=-1;
        for (uint32_t q=0;q<qfCount;q++) {
            if (qfs[q].queueFlags & VK_QUEUE_GRAPHICS_BIT) { if (gfx<0) gfx=static_cast<int>(q); }
            if (!headless) {
                VkBool32 sup=VK_FALSE; vkGetPhysicalDeviceSurfaceSupportKHR(phys[i],q,impl->surface,&sup);
                if (sup) { if (pres<0) pres=static_cast<int>(q); }
            }
        }
        if (gfx>=0 && (headless || pres>=0)) {
            impl->phys=phys[i]; impl->queueFamily=static_cast<uint32_t>(gfx); break;
        }
    }
    if (impl->phys==VK_NULL_HANDLE) { Shutdown(); return false; }

    // depth format
    auto fmtSupported=[&](VkFormat f,VkImageTiling t,VkFormatFeatureFlags feat){
        VkFormatProperties p; vkGetPhysicalDeviceFormatProperties(impl->phys,f,&p);
        if (t==VK_IMAGE_TILING_OPTIMAL) return (p.optimalTilingFeatures&feat)==feat;
        return (p.linearTilingFeatures&feat)==feat;
    };
    if (!fmtSupported(VK_FORMAT_D32_SFLOAT,VK_IMAGE_TILING_OPTIMAL,VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT)) {
        if (fmtSupported(VK_FORMAT_D24_UNORM_S8_UINT,VK_IMAGE_TILING_OPTIMAL,VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT)) impl->depthFormat=VK_FORMAT_D24_UNORM_S8_UINT;
        else if (fmtSupported(VK_FORMAT_D16_UNORM,VK_IMAGE_TILING_OPTIMAL,VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT)) impl->depthFormat=VK_FORMAT_D16_UNORM;
    }

    // device
    float prio=1.0f;
    VkDeviceQueueCreateInfo qci{}; qci.sType=VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO; qci.queueFamilyIndex=impl->queueFamily; qci.queueCount=1; qci.pQueuePriorities=&prio;
    std::vector<const char*> devExts;
    if (!headless) devExts.push_back(VK_KHR_SWAPCHAIN_EXTENSION_NAME);
    VkDeviceCreateInfo dci{}; dci.sType=VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO; dci.queueCreateInfoCount=1; dci.pQueueCreateInfos=&qci; dci.enabledExtensionCount=static_cast<uint32_t>(devExts.size()); dci.ppEnabledExtensionNames=devExts.data();
    if (vkCreateDevice(impl->phys,&dci,nullptr,&impl->device)!=VK_SUCCESS) { Shutdown(); return false; }
    vkGetDeviceQueue(impl->device,impl->queueFamily,0,&impl->queue);

    // command pool
    VkCommandPoolCreateInfo cpci{}; cpci.sType=VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO; cpci.flags=VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT; cpci.queueFamilyIndex=impl->queueFamily;
    vkCreateCommandPool(impl->device,&cpci,nullptr,&impl->cmdPool);

    // descriptor layout
    VkDescriptorSetLayoutBinding b{}; b.binding=0; b.descriptorType=VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER; b.descriptorCount=1; b.stageFlags=VK_SHADER_STAGE_VERTEX_BIT;
    VkDescriptorSetLayoutCreateInfo dlci{}; dlci.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO; dlci.bindingCount=1; dlci.pBindings=&b;
    vkCreateDescriptorSetLayout(impl->device,&dlci,nullptr,&impl->descLayout);

    VkPipelineLayoutCreateInfo plci{}; plci.sType=VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO; plci.setLayoutCount=1; plci.pSetLayouts=&impl->descLayout;
    vkCreatePipelineLayout(impl->device,&plci,nullptr,&impl->pipeLayout);

    // render pass
    VkAttachmentDescription colorAtt{}; colorAtt.format = headless ? impl->colorFormat : impl->swapFormat; colorAtt.samples=VK_SAMPLE_COUNT_1_BIT; colorAtt.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR; colorAtt.storeOp=VK_ATTACHMENT_STORE_OP_STORE; colorAtt.initialLayout=VK_IMAGE_LAYOUT_UNDEFINED; colorAtt.finalLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    VkAttachmentDescription depthAtt{}; depthAtt.format=impl->depthFormat; depthAtt.samples=VK_SAMPLE_COUNT_1_BIT; depthAtt.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR; depthAtt.storeOp=VK_ATTACHMENT_STORE_OP_DONT_CARE; depthAtt.initialLayout=VK_IMAGE_LAYOUT_UNDEFINED; depthAtt.finalLayout=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    VkAttachmentReference colorRef{0,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    VkAttachmentReference depthRef{1,VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    VkSubpassDescription sub{}; sub.pipelineBindPoint=VK_PIPELINE_BIND_POINT_GRAPHICS; sub.colorAttachmentCount=1; sub.pColorAttachments=&colorRef; sub.pDepthStencilAttachment=&depthRef;
    VkAttachmentDescription atts[2]={colorAtt,depthAtt};
    VkRenderPassCreateInfo rpci{}; rpci.sType=VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO; rpci.attachmentCount=2; rpci.pAttachments=atts; rpci.subpassCount=1; rpci.pSubpasses=&sub;
    vkCreateRenderPass(impl->device,&rpci,nullptr,&impl->renderPass);

    // pipelines
    auto makePipe=[&](const char* vname,const char* fname,VkPrimitiveTopology topo)->VkPipeline{
        auto vcode=readFile(std::string(PV_SHADER_DIR)+"/"+vname);
        auto fcode=readFile(std::string(PV_SHADER_DIR)+"/"+fname);
        VkShaderModule vs=createShaderModule(impl->device,vcode);
        VkShaderModule fs=createShaderModule(impl->device,fcode);
        VkPipelineShaderStageCreateInfo stages[2]{};
        stages[0].sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO; stages[0].stage=VK_SHADER_STAGE_VERTEX_BIT; stages[0].module=vs; stages[0].pName="main";
        stages[1].sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO; stages[1].stage=VK_SHADER_STAGE_FRAGMENT_BIT; stages[1].module=fs; stages[1].pName="main";
        VkVertexInputBindingDescription bind{}; bind.binding=0; bind.stride=40; bind.inputRate=VK_VERTEX_INPUT_RATE_VERTEX;
        VkVertexInputAttributeDescription attrs[3]{};
        attrs[0].binding=0; attrs[0].location=0; attrs[0].format=VK_FORMAT_R32G32B32_SFLOAT; attrs[0].offset=0;
        attrs[1].binding=0; attrs[1].location=1; attrs[1].format=VK_FORMAT_R32G32B32_SFLOAT; attrs[1].offset=12;
        attrs[2].binding=0; attrs[2].location=2; attrs[2].format=VK_FORMAT_R32G32B32A32_SFLOAT; attrs[2].offset=24;
        VkPipelineVertexInputStateCreateInfo vis{}; vis.sType=VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO; vis.vertexBindingDescriptionCount=1; vis.pVertexBindingDescriptions=&bind; vis.vertexAttributeDescriptionCount=3; vis.pVertexAttributeDescriptions=attrs;
        VkPipelineInputAssemblyStateCreateInfo ias{}; ias.sType=VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO; ias.topology=topo;
        VkPipelineViewportStateCreateInfo vps{}; vps.sType=VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO; vps.viewportCount=1; vps.scissorCount=1;
        VkPipelineRasterizationStateCreateInfo ras{}; ras.sType=VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO; ras.polygonMode=VK_POLYGON_MODE_FILL; ras.cullMode=VK_CULL_MODE_NONE; ras.frontFace=VK_FRONT_FACE_COUNTER_CLOCKWISE; ras.lineWidth=1.0f;
        VkPipelineMultisampleStateCreateInfo ms{}; ms.sType=VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO; ms.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
        VkPipelineDepthStencilStateCreateInfo ds{}; ds.sType=VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO; ds.depthTestEnable=VK_TRUE; ds.depthWriteEnable=VK_TRUE; ds.depthCompareOp=VK_COMPARE_OP_LESS;
        VkPipelineColorBlendAttachmentState cba{}; cba.colorWriteMask=VK_COLOR_COMPONENT_R_BIT|VK_COLOR_COMPONENT_G_BIT|VK_COLOR_COMPONENT_B_BIT|VK_COLOR_COMPONENT_A_BIT;
        cba.blendEnable=VK_TRUE; cba.srcColorBlendFactor=VK_BLEND_FACTOR_SRC_ALPHA; cba.dstColorBlendFactor=VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA; cba.colorBlendOp=VK_BLEND_OP_ADD;
        cba.srcAlphaBlendFactor=VK_BLEND_FACTOR_ONE; cba.dstAlphaBlendFactor=VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA; cba.alphaBlendOp=VK_BLEND_OP_ADD;
        VkPipelineColorBlendStateCreateInfo cbs{}; cbs.sType=VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO; cbs.attachmentCount=1; cbs.pAttachments=&cba;
        VkDynamicState dyns[2]={VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dsi{}; dsi.sType=VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO; dsi.dynamicStateCount=2; dsi.pDynamicStates=dyns;
        VkGraphicsPipelineCreateInfo gpci{}; gpci.sType=VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO; gpci.stageCount=2; gpci.pStages=stages; gpci.pVertexInputState=&vis; gpci.pInputAssemblyState=&ias; gpci.pViewportState=&vps; gpci.pRasterizationState=&ras; gpci.pMultisampleState=&ms; gpci.pDepthStencilState=&ds; gpci.pColorBlendState=&cbs; gpci.pDynamicState=&dsi; gpci.layout=impl->pipeLayout; gpci.renderPass=impl->renderPass; gpci.subpass=0;
        VkPipeline p; vkCreateGraphicsPipelines(impl->device,VK_NULL_HANDLE,1,&gpci,nullptr,&p);
        vkDestroyShaderModule(impl->device,vs,nullptr); vkDestroyShaderModule(impl->device,fs,nullptr);
        return p;
    };
    impl->solidPipe = makePipe("solid.vert.spv","solid.frag.spv",VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST);
    impl->linePipe = makePipe("wireframe.vert.spv","wireframe.frag.spv",VK_PRIMITIVE_TOPOLOGY_LINE_LIST);

    // headless color/depth images
    if (headless) {
        impl->createImage(static_cast<uint32_t>(width),static_cast<uint32_t>(height),impl->colorFormat,VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT,impl->colorImg,impl->colorMem);
        impl->createImage(static_cast<uint32_t>(width),static_cast<uint32_t>(height),impl->depthFormat,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,impl->depthImg,impl->depthMem);
        VkImageViewCreateInfo civ{}; civ.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; civ.image=impl->colorImg; civ.viewType=VK_IMAGE_VIEW_TYPE_2D; civ.format=impl->colorFormat; civ.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
        vkCreateImageView(impl->device,&civ,nullptr,&impl->colorView);
        VkImageViewCreateInfo div{}; div.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; div.image=impl->depthImg; div.viewType=VK_IMAGE_VIEW_TYPE_2D; div.format=impl->depthFormat; div.subresourceRange={VK_IMAGE_ASPECT_DEPTH_BIT,0,1,0,1};
        vkCreateImageView(impl->device,&div,nullptr,&impl->depthView);
        VkImageView ivs[2]={impl->colorView,impl->depthView};
        VkFramebufferCreateInfo fci{}; fci.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO; fci.renderPass=impl->renderPass; fci.attachmentCount=2; fci.pAttachments=ivs; fci.width=static_cast<uint32_t>(width); fci.height=static_cast<uint32_t>(height); fci.layers=1;
        vkCreateFramebuffer(impl->device,&fci,nullptr,&impl->framebuffer);
    } else {
        // swapchain creation
        VkSurfaceCapabilitiesKHR caps; vkGetPhysicalDeviceSurfaceCapabilitiesKHR(impl->phys,impl->surface,&caps);
        uint32_t fc=0; vkGetPhysicalDeviceSurfaceFormatsKHR(impl->phys,impl->surface,&fc,nullptr);
        std::vector<VkSurfaceFormatKHR> fmts(fc); vkGetPhysicalDeviceSurfaceFormatsKHR(impl->phys,impl->surface,&fc,fmts.data());
        for (auto& f: fmts) if (f.format==VK_FORMAT_B8G8R8A8_UNORM || f.format==VK_FORMAT_B8G8R8A8_SRGB) { impl->swapFormat=f.format; break; }
        if (fc>0 && impl->swapFormat==VK_FORMAT_B8G8R8A8_SRGB && fmts[0].format!=VK_FORMAT_B8G8R8A8_SRGB) impl->swapFormat=fmts[0].format;
        VkExtent2D ext = caps.currentExtent;
        if (ext.width==0xFFFFFFFF) { ext.width=std::min(std::max(static_cast<uint32_t>(width),static_cast<uint32_t>(caps.minImageExtent.width)),static_cast<uint32_t>(caps.maxImageExtent.width)); ext.height=std::min(std::max(static_cast<uint32_t>(height),static_cast<uint32_t>(caps.minImageExtent.height)),static_cast<uint32_t>(caps.maxImageExtent.height)); }
        impl->extent=ext;
        VkSwapchainCreateInfoKHR sci{}; sci.sType=VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR; sci.surface=impl->surface; sci.minImageCount=std::max(2u,caps.minImageCount); if (caps.maxImageCount>0) sci.minImageCount=std::min(sci.minImageCount,caps.maxImageCount); sci.imageFormat=impl->swapFormat; sci.imageColorSpace=fmts[0].colorSpace; sci.imageExtent=ext; sci.imageArrayLayers=1; sci.imageUsage=VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT; sci.imageSharingMode=VK_SHARING_MODE_EXCLUSIVE; sci.preTransform=caps.currentTransform; sci.compositeAlpha=VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR; sci.presentMode=VK_PRESENT_MODE_FIFO_KHR; sci.clipped=VK_TRUE; sci.oldSwapchain=VK_NULL_HANDLE;
        vkCreateSwapchainKHR(impl->device,&sci,nullptr,&impl->swapchain);
        uint32_t ic=0; vkGetSwapchainImagesKHR(impl->device,impl->swapchain,&ic,nullptr); impl->swapImages.resize(ic); vkGetSwapchainImagesKHR(impl->device,impl->swapchain,&ic,impl->swapImages.data());
        impl->swapViews.resize(ic); impl->swapFbs.resize(ic);
        for (uint32_t i=0;i<ic;i++){
            VkImageViewCreateInfo iv{}; iv.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; iv.image=impl->swapImages[i]; iv.viewType=VK_IMAGE_VIEW_TYPE_2D; iv.format=impl->swapFormat; iv.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
            vkCreateImageView(impl->device,&iv,nullptr,&impl->swapViews[i]);
            // depth image shared? create per swapchain? For simplicity create one depth image
        }
        // create one depth image for swapchain
        impl->createImage(ext.width,ext.height,impl->depthFormat,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,impl->depthImg,impl->depthMem);
        VkImageViewCreateInfo div{}; div.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; div.image=impl->depthImg; div.viewType=VK_IMAGE_VIEW_TYPE_2D; div.format=impl->depthFormat; div.subresourceRange={VK_IMAGE_ASPECT_DEPTH_BIT,0,1,0,1};
        vkCreateImageView(impl->device,&div,nullptr,&impl->depthView);
        for (uint32_t i=0;i<ic;i++){
            VkImageView ivs[2]={impl->swapViews[i],impl->depthView};
            VkFramebufferCreateInfo fci{}; fci.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO; fci.renderPass=impl->renderPass; fci.attachmentCount=2; fci.pAttachments=ivs; fci.width=ext.width; fci.height=ext.height; fci.layers=1;
            vkCreateFramebuffer(impl->device,&fci,nullptr,&impl->swapFbs[i]);
        }
    }

    // frame resources
    impl->cmds.resize(Impl::MAX_FRAMES);
    VkCommandBufferAllocateInfo cbai{}; cbai.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO; cbai.commandPool=impl->cmdPool; cbai.level=VK_COMMAND_BUFFER_LEVEL_PRIMARY; cbai.commandBufferCount=Impl::MAX_FRAMES;
    vkAllocateCommandBuffers(impl->device,&cbai,impl->cmds.data());

    impl->fences.resize(Impl::MAX_FRAMES);
    impl->imageAvail.resize(Impl::MAX_FRAMES);
    impl->renderFinished.resize(Impl::MAX_FRAMES);
    for (size_t i=0;i<Impl::MAX_FRAMES;i++){
        VkFenceCreateInfo fci{}; fci.sType=VK_STRUCTURE_TYPE_FENCE_CREATE_INFO; fci.flags=VK_FENCE_CREATE_SIGNALED_BIT;
        vkCreateFence(impl->device,&fci,nullptr,&impl->fences[i]);
        VkSemaphoreCreateInfo sci{}; sci.sType=VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        vkCreateSemaphore(impl->device,&sci,nullptr,&impl->imageAvail[i]);
        vkCreateSemaphore(impl->device,&sci,nullptr,&impl->renderFinished[i]);
    }
    // per-frame buffers
    impl->solidVB.resize(Impl::MAX_FRAMES);
    impl->lineVB.resize(Impl::MAX_FRAMES);
    impl->ubo.resize(Impl::MAX_FRAMES);
    impl->staging.resize(Impl::MAX_FRAMES);
    impl->descPools.resize(Impl::MAX_FRAMES);
    impl->descSets.resize(Impl::MAX_FRAMES);
    for (size_t i=0;i<Impl::MAX_FRAMES;i++){
        impl->createBuffer(4*1024*1024, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, impl->solidVB[i]);
        impl->createBuffer(4*1024*1024, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, impl->lineVB[i]);
        impl->createBuffer(256, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, impl->ubo[i]);
        // descriptor pool
        VkDescriptorPoolSize ps{}; ps.type=VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER; ps.descriptorCount=1;
        VkDescriptorPoolCreateInfo dpci{}; dpci.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO; dpci.maxSets=1; dpci.poolSizeCount=1; dpci.pPoolSizes=&ps;
        vkCreateDescriptorPool(impl->device,&dpci,nullptr,&impl->descPools[i]);
        VkDescriptorSetAllocateInfo dsai{}; dsai.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO; dsai.descriptorPool=impl->descPools[i]; dsai.descriptorSetCount=1; dsai.pSetLayouts=&impl->descLayout;
        vkAllocateDescriptorSets(impl->device,&dsai,&impl->descSets[i]);
        VkDescriptorBufferInfo dbi{}; dbi.buffer=impl->ubo[i].b; dbi.offset=0; dbi.range=256;
        VkWriteDescriptorSet w{}; w.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET; w.dstSet=impl->descSets[i]; w.dstBinding=0; w.descriptorCount=1; w.descriptorType=VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER; w.pBufferInfo=&dbi;
        vkUpdateDescriptorSets(impl->device,1,&w,0,nullptr);
        if (headless) {
            impl->createBuffer(static_cast<VkDeviceSize>(width)*static_cast<VkDeviceSize>(height)*4, VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, impl->staging[i]);
        }
    }

    // store
    g_impls[this]=std::move(impl);
    // sync header fields
    Impl& I=*g_impls[this];
    m_headless=headless;
    m_width=width; m_height=height;
    m_instance=I.instance;
    m_physicalDevice=I.phys;
    m_device=I.device;
    m_queue=I.queue;
    m_queueFamilyIndex=I.queueFamily;
    m_commandPool=I.cmdPool;
    m_renderPass=I.renderPass;
    m_extent=I.extent;
    m_swapchain=I.swapchain;
    m_swapchainFormat=I.swapFormat;
    g_active=this;
    return true;
}

void VulkanRenderer::Shutdown() {
    auto it=g_impls.find(this);
    if (it==g_impls.end()) return;
    Impl& I=*it->second;
    if (I.device) vkDeviceWaitIdle(I.device);
    // Free the command buffers first: they record references to the per-frame
    // buffers, so they must be gone before those buffers are destroyed (otherwise
    // validation reports vkDestroyBuffer on a buffer still referenced by a cmd buffer).
    if (I.cmdPool) { vkResetCommandPool(I.device,I.cmdPool,0); vkFreeCommandBuffers(I.device,I.cmdPool,Impl::MAX_FRAMES,I.cmds.data()); vkDestroyCommandPool(I.device,I.cmdPool,nullptr); }
    // destroy per-frame
    for (size_t i=0;i<Impl::MAX_FRAMES;i++){
        I.destroyBuffer(I.solidVB[i]);
        I.destroyBuffer(I.lineVB[i]);
        I.destroyBuffer(I.ubo[i]);
        I.destroyBuffer(I.staging[i]);
        if (I.descPools[i]) vkDestroyDescriptorPool(I.device,I.descPools[i],nullptr);
        if (I.fences[i]) vkDestroyFence(I.device,I.fences[i],nullptr);
        if (I.imageAvail[i]) vkDestroySemaphore(I.device,I.imageAvail[i],nullptr);
        if (I.renderFinished[i]) vkDestroySemaphore(I.device,I.renderFinished[i],nullptr);
    }
    if (I.linePipe) vkDestroyPipeline(I.device,I.linePipe,nullptr);
    if (I.solidPipe) vkDestroyPipeline(I.device,I.solidPipe,nullptr);
    if (I.pipeLayout) vkDestroyPipelineLayout(I.device,I.pipeLayout,nullptr);
    if (I.descLayout) vkDestroyDescriptorSetLayout(I.device,I.descLayout,nullptr);
    if (I.renderPass) vkDestroyRenderPass(I.device,I.renderPass,nullptr);
    // headless images
    if (I.colorView) vkDestroyImageView(I.device,I.colorView,nullptr);
    if (I.depthView) vkDestroyImageView(I.device,I.depthView,nullptr);
    if (I.colorImg) vkDestroyImage(I.device,I.colorImg,nullptr);
    if (I.colorMem) vkFreeMemory(I.device,I.colorMem,nullptr);
    if (I.depthImg) vkDestroyImage(I.device,I.depthImg,nullptr);
    if (I.depthMem) vkFreeMemory(I.device,I.depthMem,nullptr);
    if (I.framebuffer) vkDestroyFramebuffer(I.device,I.framebuffer,nullptr);
    // swapchain
    if (I.swapchain) {
        for (auto fb: I.swapFbs) if(fb) vkDestroyFramebuffer(I.device,fb,nullptr);
        for (auto v: I.swapViews) if(v) vkDestroyImageView(I.device,v,nullptr);
        vkDestroySwapchainKHR(I.device,I.swapchain,nullptr);
    }
    if (I.depthView && !I.headless) {} // already
    if (I.surface) vkDestroySurfaceKHR(I.instance,I.surface,nullptr);
    if (I.debugMessenger) { auto fn=reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(I.instance,"vkDestroyDebugUtilsMessengerEXT")); if(fn) fn(I.instance,I.debugMessenger,nullptr); }
    if (I.device) vkDestroyDevice(I.device,nullptr);
    if (I.instance) vkDestroyInstance(I.instance,nullptr);
    I={};
    g_impls.erase(it);
    if (g_active==this) g_active=nullptr;
    m_instance=VK_NULL_HANDLE; m_physicalDevice=VK_NULL_HANDLE; m_device=VK_NULL_HANDLE; m_queue=VK_NULL_HANDLE; m_commandPool=VK_NULL_HANDLE; m_renderPass=VK_NULL_HANDLE; m_swapchain=VK_NULL_HANDLE;
}


bool VulkanRenderer::DrawFrame(const pv::FrameGeometry* geo, const void* imguiDrawData) {
    auto it=g_impls.find(this);
    if (it==g_impls.end()) return false;
    Impl& I=*it->second;
    if (!I.device) return false;
    uint32_t fi = I.currentFrame % Impl::MAX_FRAMES;
    vkWaitForFences(I.device,1,&I.fences[fi],VK_TRUE,UINT64_MAX);
    vkResetFences(I.device,1,&I.fences[fi]);
    uint32_t solidCount = geo ? geo->solidCount : 0;
    uint32_t lineCount = geo ? geo->lineCount : 0;
    if (geo && geo->solid && solidCount>0) {
        size_t bytes=static_cast<size_t>(solidCount)*sizeof(pv::Vertex);
        if (bytes>I.solidVB[fi].size) solidCount=static_cast<uint32_t>(I.solidVB[fi].size/sizeof(pv::Vertex));
        memcpy(I.solidVB[fi].ptr,geo->solid,static_cast<size_t>(solidCount)*sizeof(pv::Vertex));
    }
    if (geo && geo->lines && lineCount>0) {
        size_t bytes=static_cast<size_t>(lineCount)*sizeof(pv::Vertex);
        if (bytes>I.lineVB[fi].size) lineCount=static_cast<uint32_t>(I.lineVB[fi].size/sizeof(pv::Vertex));
        memcpy(I.lineVB[fi].ptr,geo->lines,static_cast<size_t>(lineCount)*sizeof(pv::Vertex));
    }
    if (geo) {
        float mvp[16];
        for (int c=0;c<4;c++) for (int r=0;r<4;r++) {
            float s=0; for (int k=0;k<4;k++) s+=geo->proj[k*4+r]*geo->view[c*4+k];
            mvp[c*4+r]=s;
        }
        memcpy(I.ubo[fi].ptr,mvp,64);
    }
    VkCommandBuffer cmd=I.cmds[fi];
    vkResetCommandBuffer(cmd,0);
    VkCommandBufferBeginInfo bi{}; bi.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    vkBeginCommandBuffer(cmd,&bi);

    uint32_t imgIndex=0;
    if (!I.headless) {
        VkResult r=vkAcquireNextImageKHR(I.device,I.swapchain,UINT64_MAX,I.imageAvail[fi],VK_NULL_HANDLE,&imgIndex);
        if (r!=VK_SUCCESS && r!=VK_SUBOPTIMAL_KHR) { vkEndCommandBuffer(cmd); return false; }
    }

    VkRenderPassBeginInfo rpbi{}; rpbi.sType=VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO; rpbi.renderPass=I.renderPass;
    if (I.headless) rpbi.framebuffer=I.framebuffer; else rpbi.framebuffer=I.swapFbs[imgIndex];
    rpbi.renderArea.offset={0,0};
    rpbi.renderArea.extent=I.headless?VkExtent2D{static_cast<uint32_t>(I.width),static_cast<uint32_t>(I.height)}:I.extent;
    VkClearValue clears[2]; clears[0].color={{0.10f,0.11f,0.14f,1.0f}}; clears[1].depthStencil={1.0f,0};
    rpbi.clearValueCount=2; rpbi.pClearValues=clears;
    vkCmdBeginRenderPass(cmd,&rpbi,VK_SUBPASS_CONTENTS_INLINE);

    VkViewport vp{}; vp.x=0; vp.y=0; vp.width=static_cast<float>(rpbi.renderArea.extent.width); vp.height=static_cast<float>(rpbi.renderArea.extent.height); vp.minDepth=0; vp.maxDepth=1;
    vkCmdSetViewport(cmd,0,1,&vp);
    VkRect2D sc{{0,0},rpbi.renderArea.extent}; vkCmdSetScissor(cmd,0,1,&sc);

    if (solidCount>0) {
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,I.solidPipe);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,I.pipeLayout,0,1,&I.descSets[fi],0,nullptr);
        VkBuffer vb=I.solidVB[fi].b; VkDeviceSize off=0; vkCmdBindVertexBuffers(cmd,0,1,&vb,&off);
        vkCmdDraw(cmd,solidCount,1,0,0);
    }
    if (lineCount>0) {
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,I.linePipe);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,I.pipeLayout,0,1,&I.descSets[fi],0,nullptr);
        VkBuffer vb=I.lineVB[fi].b; VkDeviceSize off=0; vkCmdBindVertexBuffers(cmd,0,1,&vb,&off);
        vkCmdDraw(cmd,lineCount,1,0,0);
    }
    if (imguiDrawData) {
        ImGui_ImplVulkan_RenderDrawData(reinterpret_cast<ImDrawData*>(const_cast<void*>(imguiDrawData)),cmd);
    }
    vkCmdEndRenderPass(cmd);

    if (I.headless) {
        VkImageMemoryBarrier b{}; b.sType=VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER; b.oldLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL; b.newLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL; b.srcQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED; b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED; b.image=I.colorImg; b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1}; b.srcAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT; b.dstAccessMask=VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,0,0,nullptr,0,nullptr,1,&b);
        VkBufferImageCopy c{}; c.imageSubresource={VK_IMAGE_ASPECT_COLOR_BIT,0,0,1}; c.imageExtent={static_cast<uint32_t>(I.width),static_cast<uint32_t>(I.height),1};
        vkCmdCopyImageToBuffer(cmd,I.colorImg,VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,I.staging[fi].b,1,&c);
        b.oldLayout=VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL; b.newLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL; b.srcAccessMask=VK_ACCESS_TRANSFER_READ_BIT; b.dstAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,0,0,nullptr,0,nullptr,1,&b);
    } else {
        // Transition the swapchain image from the render pass final layout
        // (COLOR_ATTACHMENT_OPTIMAL) to PRESENT_SRC_KHR before presenting,
        // otherwise the image is presented in an invalid layout.
        VkImageMemoryBarrier b{}; b.sType=VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
        b.oldLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL; b.newLayout=VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        b.srcQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED; b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
        b.image=I.swapImages[imgIndex]; b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
        b.srcAccessMask=VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT; b.dstAccessMask=0;
        vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,0,0,nullptr,0,nullptr,1,&b);
    }
    vkEndCommandBuffer(cmd);

    if (I.headless) {
        VkSubmitInfo si{}; si.sType=VK_STRUCTURE_TYPE_SUBMIT_INFO; si.commandBufferCount=1; si.pCommandBuffers=&cmd;
        vkQueueSubmit(I.queue,1,&si,I.fences[fi]);
        vkWaitForFences(I.device,1,&I.fences[fi],VK_TRUE,UINT64_MAX);
        I.lastFrame.assign(static_cast<size_t>(I.width)*static_cast<size_t>(I.height)*4,0);
        uint8_t* src=static_cast<uint8_t*>(I.staging[fi].ptr);
        for (size_t i=0;i<static_cast<size_t>(I.width)*static_cast<size_t>(I.height);i++) {
            I.lastFrame[i*4+0]=src[i*4+2];
            I.lastFrame[i*4+1]=src[i*4+1];
            I.lastFrame[i*4+2]=src[i*4+0];
            I.lastFrame[i*4+3]=src[i*4+3];
        }
    } else {
        VkPipelineStageFlags waitStage=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        VkSubmitInfo si{}; si.sType=VK_STRUCTURE_TYPE_SUBMIT_INFO; si.waitSemaphoreCount=1; si.pWaitSemaphores=&I.imageAvail[fi]; si.pWaitDstStageMask=&waitStage; si.commandBufferCount=1; si.pCommandBuffers=&cmd; si.signalSemaphoreCount=1; si.pSignalSemaphores=&I.renderFinished[fi];
        vkQueueSubmit(I.queue,1,&si,I.fences[fi]);
        VkPresentInfoKHR pi{}; pi.sType=VK_STRUCTURE_TYPE_PRESENT_INFO_KHR; pi.waitSemaphoreCount=1; pi.pWaitSemaphores=&I.renderFinished[fi]; pi.swapchainCount=1; pi.pSwapchains=&I.swapchain; pi.pImageIndices=&imgIndex;
        vkQueuePresentKHR(I.queue,&pi);
    }
    I.currentFrame=(I.currentFrame+1)%Impl::MAX_FRAMES;
    return true;
}

void VulkanRenderer::DumpPNG(const char* path) {
    auto it=g_impls.find(this);
    if (it==g_impls.end()) return;
    Impl& I=*it->second;
    if (I.lastFrame.empty()) { std::fprintf(stderr,"Warning: no frame captured\n"); return; }
    stbi_write_png(path,I.width,I.height,4,I.lastFrame.data(),I.width*4);
}

bool VulkanRenderer::Resize(int w,int h) {
    auto it=g_impls.find(this);
    if (it==g_impls.end()) return false;
    Impl& I=*it->second;
    if (!I.device) return false;
    vkDeviceWaitIdle(I.device);
    I.width=w; I.height=h; m_width=w; m_height=h;
    if (I.headless) {
        if (I.colorView) vkDestroyImageView(I.device,I.colorView,nullptr);
        if (I.depthView) vkDestroyImageView(I.device,I.depthView,nullptr);
        if (I.colorImg) vkDestroyImage(I.device,I.colorImg,nullptr);
        if (I.colorMem) vkFreeMemory(I.device,I.colorMem,nullptr);
        if (I.depthImg) vkDestroyImage(I.device,I.depthImg,nullptr);
        if (I.depthMem) vkFreeMemory(I.device,I.depthMem,nullptr);
        if (I.framebuffer) vkDestroyFramebuffer(I.device,I.framebuffer,nullptr);
        I.createImage(static_cast<uint32_t>(w),static_cast<uint32_t>(h),I.colorFormat,VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT,I.colorImg,I.colorMem);
        I.createImage(static_cast<uint32_t>(w),static_cast<uint32_t>(h),I.depthFormat,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,I.depthImg,I.depthMem);
        VkImageViewCreateInfo civ{}; civ.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; civ.image=I.colorImg; civ.viewType=VK_IMAGE_VIEW_TYPE_2D; civ.format=I.colorFormat; civ.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
        vkCreateImageView(I.device,&civ,nullptr,&I.colorView);
        VkImageViewCreateInfo div{}; div.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; div.image=I.depthImg; div.viewType=VK_IMAGE_VIEW_TYPE_2D; div.format=I.depthFormat; div.subresourceRange={VK_IMAGE_ASPECT_DEPTH_BIT,0,1,0,1};
        vkCreateImageView(I.device,&div,nullptr,&I.depthView);
        VkImageView ivs[2]={I.colorView,I.depthView};
        VkFramebufferCreateInfo fci{}; fci.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO; fci.renderPass=I.renderPass; fci.attachmentCount=2; fci.pAttachments=ivs; fci.width=static_cast<uint32_t>(w); fci.height=static_cast<uint32_t>(h); fci.layers=1;
        vkCreateFramebuffer(I.device,&fci,nullptr,&I.framebuffer);
        for (size_t i=0;i<Impl::MAX_FRAMES;i++){ I.destroyBuffer(I.staging[i]); I.createBuffer(static_cast<VkDeviceSize>(w)*static_cast<VkDeviceSize>(h)*4,VK_BUFFER_USAGE_TRANSFER_DST_BIT,VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,I.staging[i]); }
    } else {
        RecreateSwapchain();
    }
    return true;
}

void VulkanRenderer::RecreateSwapchain() {
    auto it=g_impls.find(this);
    if (it==g_impls.end()) return;
    Impl& I=*it->second;
    if (I.headless) return;
    if (!I.device || !I.surface) return;
    vkDeviceWaitIdle(I.device);
    for (auto fb: I.swapFbs) if(fb) vkDestroyFramebuffer(I.device,fb,nullptr);
    I.swapFbs.clear();
    for (auto v: I.swapViews) if(v) vkDestroyImageView(I.device,v,nullptr);
    I.swapViews.clear();
    I.swapImages.clear();
    if (I.swapchain) { vkDestroySwapchainKHR(I.device,I.swapchain,nullptr); I.swapchain=VK_NULL_HANDLE; }
    VkSurfaceCapabilitiesKHR caps; vkGetPhysicalDeviceSurfaceCapabilitiesKHR(I.phys,I.surface,&caps);
    if (caps.currentExtent.width==0 || caps.currentExtent.height==0) return;
    uint32_t fc=0; vkGetPhysicalDeviceSurfaceFormatsKHR(I.phys,I.surface,&fc,nullptr);
    std::vector<VkSurfaceFormatKHR> fmts(fc); vkGetPhysicalDeviceSurfaceFormatsKHR(I.phys,I.surface,&fc,fmts.data());
    VkExtent2D ext=caps.currentExtent;
    if (ext.width==0xFFFFFFFF) { ext.width=std::min(std::max(static_cast<uint32_t>(I.width),static_cast<uint32_t>(caps.minImageExtent.width)),static_cast<uint32_t>(caps.maxImageExtent.width)); ext.height=std::min(std::max(static_cast<uint32_t>(I.height),static_cast<uint32_t>(caps.minImageExtent.height)),static_cast<uint32_t>(caps.maxImageExtent.height)); }
    I.extent=ext; I.width=static_cast<int>(ext.width); I.height=static_cast<int>(ext.height); m_width=static_cast<int>(ext.width); m_height=static_cast<int>(ext.height);
    VkSwapchainCreateInfoKHR sci{}; sci.sType=VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR; sci.surface=I.surface; sci.minImageCount=std::max(2u,caps.minImageCount); if (caps.maxImageCount>0) sci.minImageCount=std::min(sci.minImageCount,caps.maxImageCount); sci.imageFormat=I.swapFormat; sci.imageColorSpace=fmts.empty()?VK_COLOR_SPACE_SRGB_NONLINEAR_KHR:fmts[0].colorSpace; sci.imageExtent=ext; sci.imageArrayLayers=1; sci.imageUsage=VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT; sci.imageSharingMode=VK_SHARING_MODE_EXCLUSIVE; sci.preTransform=caps.currentTransform; sci.compositeAlpha=VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR; sci.presentMode=VK_PRESENT_MODE_FIFO_KHR; sci.clipped=VK_TRUE; sci.oldSwapchain=VK_NULL_HANDLE;
    vkCreateSwapchainKHR(I.device,&sci,nullptr,&I.swapchain);
    m_swapchain=I.swapchain;
    uint32_t ic=0; vkGetSwapchainImagesKHR(I.device,I.swapchain,&ic,nullptr); I.swapImages.resize(ic); vkGetSwapchainImagesKHR(I.device,I.swapchain,&ic,I.swapImages.data());
    I.swapViews.resize(ic); I.swapFbs.resize(ic);
    for (uint32_t i=0;i<ic;i++){
        VkImageViewCreateInfo iv{}; iv.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; iv.image=I.swapImages[i]; iv.viewType=VK_IMAGE_VIEW_TYPE_2D; iv.format=I.swapFormat; iv.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
        vkCreateImageView(I.device,&iv,nullptr,&I.swapViews[i]);
    }
    if (I.depthImg) { vkDestroyImageView(I.device,I.depthView,nullptr); vkDestroyImage(I.device,I.depthImg,nullptr); vkFreeMemory(I.device,I.depthMem,nullptr); }
    I.createImage(ext.width,ext.height,I.depthFormat,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,I.depthImg,I.depthMem);
    VkImageViewCreateInfo div{}; div.sType=VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO; div.image=I.depthImg; div.viewType=VK_IMAGE_VIEW_TYPE_2D; div.format=I.depthFormat; div.subresourceRange={VK_IMAGE_ASPECT_DEPTH_BIT,0,1,0,1};
    vkCreateImageView(I.device,&div,nullptr,&I.depthView);
    for (uint32_t i=0;i<ic;i++){
        VkImageView ivs[2]={I.swapViews[i],I.depthView};
        VkFramebufferCreateInfo fci{}; fci.sType=VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO; fci.renderPass=I.renderPass; fci.attachmentCount=2; fci.pAttachments=ivs; fci.width=ext.width; fci.height=ext.height; fci.layers=1;
        vkCreateFramebuffer(I.device,&fci,nullptr,&I.swapFbs[i]);
    }
}

extern "C" int pv_vk_bridge_get(VkInstance* inst, VkPhysicalDevice* phys, VkDevice* dev, VkQueue* queue, uint32_t* family, uint32_t* width, uint32_t* height, uint32_t* imageCount) {
    if (!g_active) return 0;
    auto it=g_impls.find(g_active);
    if (it==g_impls.end()) return 0;
    Impl& I=*it->second;
    if (inst) *inst=I.instance;
    if (phys) *phys=I.phys;
    if (dev) *dev=I.device;
    if (queue) *queue=I.queue;
    if (family) *family=I.queueFamily;
    if (width) *width=static_cast<uint32_t>(I.width);
    if (height) *height=static_cast<uint32_t>(I.height);
    if (imageCount) *imageCount=2;
    return 1;
}