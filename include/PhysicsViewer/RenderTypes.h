#ifndef PV_RENDER_TYPES_H
#define PV_RENDER_TYPES_H

#include <cstdint>

namespace pv {

struct Vertex {
    float pos[3];
    float normal[3];
    float color[4];
};

struct FrameGeometry {
    const Vertex *solid = nullptr;
    uint32_t solidCount = 0;
    const Vertex *lines = nullptr;
    uint32_t lineCount = 0;
    float view[16] = {1.0f,0.0f,0.0f,0.0f, 0.0f,1.0f,0.0f,0.0f, 0.0f,0.0f,1.0f,0.0f, 0.0f,0.0f,0.0f,1.0f};
    float proj[16] = {1.0f,0.0f,0.0f,0.0f, 0.0f,1.0f,0.0f,0.0f, 0.0f,0.0f,1.0f,0.0f, 0.0f,0.0f,0.0f,1.0f};
    uint32_t flags = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    float time = 0.0f;
};

} /* namespace pv */

#endif /* PV_RENDER_TYPES_H */