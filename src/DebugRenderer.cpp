#include "PhysicsViewer/DebugRenderer.h"

#include <cstdint>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include <glm/glm.hpp>

namespace pv {

namespace {
// Concrete triangle batch that actually stores geometry so DrawGeometry can
// read it back. Jolt's Batch is a Ref<RefTargetVirtual>, so the concrete batch
// implements the RefTargetVirtual interface (AddRef/Release) directly.
class BatchImpl : public JPH::RefTargetVirtual {
public:
    std::vector<JPH::DebugRenderer::Vertex> mVertices;
    std::vector<uint32_t> mIndices;
    void AddRef() override { mRefCount.fetch_add(1, std::memory_order_relaxed); }
    void Release() override {
        if (mRefCount.fetch_sub(1, std::memory_order_acq_rel) == 1) delete this;
    }
private:
    std::atomic<uint32_t> mRefCount{ 0 };
};
} // namespace

DebugRenderer::DebugRenderer() : m_recordSolids(true), m_recordLines(true), m_flags(0) {
    // Build Jolt's predefined geometry (mBox, mSphere, mCylinder, ...). Without
    // this they stay null and DrawBox/DrawSphere dereference a null GeometryRef.
    Initialize();
    solid.reserve(65536);
    lines.reserve(65536);
}

DebugRenderer::~DebugRenderer() = default;

void DebugRenderer::clear() {
    solid.clear();
    lines.clear();
}

void DebugRenderer::addLine(const glm::vec3& a, const glm::vec3& b, const glm::vec4& color) {
    if (solid.size() > 3'000'000 || lines.size() > 3'000'000) {
        return;
    }
    
    pv::Vertex va{{a.x, a.y, a.z}, {0.0f, 1.0f, 0.0f}, {color.r, color.g, color.b, color.a}};
    pv::Vertex vb{{b.x, b.y, b.z}, {0.0f, 1.0f, 0.0f}, {color.r, color.g, color.b, color.a}};
    // Lines go to the line buffer only. Pushing into `solid` would misalign the
    // triangle list (every 3 vertices form a triangle).
    lines.push_back(va);
    lines.push_back(vb);
}

void DebugRenderer::addTriangle(const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, const glm::vec4& color) {
    if (solid.size() > 3'000'000) {
        return;
    }

    glm::vec3 n = glm::cross(b - a, c - a);
    float nlen = glm::length(n);
    n = (nlen > 1e-6f) ? (n / nlen) : glm::vec3(0.0f, 1.0f, 0.0f);

    solid.push_back(pv::Vertex{{a.x, a.y, a.z}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a}});
    solid.push_back(pv::Vertex{{b.x, b.y, b.z}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a}});
    solid.push_back(pv::Vertex{{c.x, c.y, c.z}, {n.x, n.y, n.z}, {color.r, color.g, color.b, color.a}});
}

void DebugRenderer::addAABB(const glm::vec3& min, const glm::vec3& max, const glm::vec4& color) {
    const glm::vec3 edges[12][2] = {
        {min, {max.x, min.y, min.z}},
        {min, {min.x, max.y, min.z}},
        {min, {min.x, min.y, max.z}},
        {{max.x, min.y, min.z}, max},
        {{min.x, max.y, min.z}, max},
        {{min.x, min.y, max.z}, max},
        {{max.x, max.y, min.z}, {min.x, max.y, max.z}},
        {{max.x, max.y, min.z}, {max.x, min.y, max.z}},
        {{max.x, max.y, min.z}, {min.x, max.y, min.z}},
        {{max.x, min.y, max.z}, {min.x, min.y, max.z}},
        {{min.x, max.y, max.z}, {max.x, max.y, max.z}},
        {{min.x, max.y, max.z}, {min.x, max.y, min.z}}
    };
    
    for (int i = 0; i < 12; ++i) {
        addLine(edges[i][0], edges[i][1], color);
    }
}

void DebugRenderer::addArrow(const glm::vec3& from, const glm::vec3& to, const glm::vec4& color) {
    addLine(from, to, color);
    
    float len = glm::length(to - from);
    if (len > 0.0f) {
        float headLen = len * 0.15f;
        glm::vec3 direction = glm::normalize(to - from);
        
        glm::vec3 side1 = glm::normalize(glm::cross(direction, glm::vec3(0.0f, 0.0f, 1.0f)));
        if (glm::length(side1) < 0.01f) {
            side1 = glm::normalize(glm::cross(direction, glm::vec3(0.0f, 1.0f, 0.0f)));
        }
        
        glm::vec3 headCenter = to - direction * headLen;
        glm::vec3 tip = to;
        glm::vec3 left = headCenter - side1 * headLen;
        glm::vec3 right = headCenter + side1 * headLen;
        
        addLine(left, tip, color);
        addLine(right, tip, color);
        addLine(left, right, color);
    }
}

void DebugRenderer::DrawLine(JPH::RVec3Arg inFrom, JPH::RVec3Arg inTo, JPH::ColorArg inColor) {
    if (!m_recordLines) {
        return;
    }
    
    glm::vec3 from(inFrom.GetX(), inFrom.GetY(), inFrom.GetZ());
    glm::vec3 to(inTo.GetX(), inTo.GetY(), inTo.GetZ());
    
    glm::vec4 color(
        static_cast<float>(inColor.r) / 255.0f,
        static_cast<float>(inColor.g) / 255.0f,
        static_cast<float>(inColor.b) / 255.0f,
        static_cast<float>(inColor.a) / 255.0f
    );
    
    addLine(from, to, color);
}

void DebugRenderer::DrawTriangle(JPH::RVec3Arg inV1, JPH::RVec3Arg inV2, JPH::RVec3Arg inV3,
                                 JPH::ColorArg inColor,
                                 JPH::DebugRenderer::ECastShadow) {
    if (!m_recordSolids) {
        return;
    }
    
    glm::vec3 v1(inV1.GetX(), inV1.GetY(), inV1.GetZ());
    glm::vec3 v2(inV2.GetX(), inV2.GetY(), inV2.GetZ());
    glm::vec3 v3(inV3.GetX(), inV3.GetY(), inV3.GetZ());
    
    glm::vec4 color(
        static_cast<float>(inColor.r) / 255.0f,
        static_cast<float>(inColor.g) / 255.0f,
        static_cast<float>(inColor.b) / 255.0f,
        static_cast<float>(inColor.a) / 255.0f
    );
    
    addTriangle(v1, v2, v3, color);
}

JPH::DebugRenderer::Batch DebugRenderer::CreateTriangleBatch(const JPH::DebugRenderer::Triangle* inTriangles, int inTriangleCount) {
    auto *batch = new BatchImpl();
    if (inTriangles && inTriangleCount > 0) {
        batch->mVertices.reserve(static_cast<size_t>(inTriangleCount) * 3);
        batch->mIndices.reserve(static_cast<size_t>(inTriangleCount) * 3);
        for (int t = 0; t < inTriangleCount; ++t) {
            const JPH::DebugRenderer::Triangle &tri = inTriangles[t];
            for (int j = 0; j < 3; ++j) {
                batch->mIndices.push_back(static_cast<uint32_t>(batch->mVertices.size()));
                batch->mVertices.push_back(tri.mV[j]);
            }
        }
    }
    return JPH::DebugRenderer::Batch(batch);
}

JPH::DebugRenderer::Batch DebugRenderer::CreateTriangleBatch(const JPH::DebugRenderer::Vertex* inVertices, int inVertexCount,
                                                 const uint32_t* inIndices, int inIndexCount) {
    auto *batch = new BatchImpl();
    if (inVertices && inVertexCount > 0)
        batch->mVertices.assign(inVertices, inVertices + inVertexCount);
    if (inIndices && inIndexCount > 0)
        batch->mIndices.assign(inIndices, inIndices + inIndexCount);
    return JPH::DebugRenderer::Batch(batch);
}

void DebugRenderer::DrawGeometry(
    JPH::RMat44Arg inModelMatrix,
    const JPH::AABox& inWorldSpaceBounds,
    float inLODScaleSq,
    JPH::ColorArg inModelColor,
    const JPH::DebugRenderer::GeometryRef& inGeometry,
    JPH::DebugRenderer::ECullMode inCullMode,
    JPH::DebugRenderer::ECastShadow inCastShadow,
    JPH::DebugRenderer::EDrawMode inDrawMode) {

    (void)inWorldSpaceBounds;
    (void)inLODScaleSq;
    (void)inCullMode;
    (void)inCastShadow;

    if (!m_recordSolids) return;
    if (inDrawMode != JPH::DebugRenderer::EDrawMode::Solid) return;

    const JPH::DebugRenderer::Geometry *geom = inGeometry.GetPtr();
    if (!geom || geom->mLODs.empty()) return;

    const JPH::DebugRenderer::Batch &batch = geom->mLODs[0].mTriangleBatch;
    BatchImpl *impl = static_cast<BatchImpl *>(batch.GetPtr());
    if (!impl) return;

    const std::vector<JPH::DebugRenderer::Vertex> &verts = impl->mVertices;
    const std::vector<uint32_t> &idx = impl->mIndices;
    if (verts.empty() || idx.size() < 3) return;

    const glm::vec4 col(
        static_cast<float>(inModelColor.r) / 255.0f,
        static_cast<float>(inModelColor.g) / 255.0f,
        static_cast<float>(inModelColor.b) / 255.0f,
        static_cast<float>(inModelColor.a) / 255.0f);

    for (size_t t = 0; t + 2 < idx.size(); t += 3) {
        if (solid.size() > 3'000'000) return;
        const JPH::DebugRenderer::Vertex &v0 = verts[idx[t + 0]];
        const JPH::DebugRenderer::Vertex &v1 = verts[idx[t + 1]];
        const JPH::DebugRenderer::Vertex &v2 = verts[idx[t + 2]];

        JPH::Vec3 wp0 = inModelMatrix * JPH::Vec3(v0.mPosition.x, v0.mPosition.y, v0.mPosition.z);
        JPH::Vec3 wp1 = inModelMatrix * JPH::Vec3(v1.mPosition.x, v1.mPosition.y, v1.mPosition.z);
        JPH::Vec3 wp2 = inModelMatrix * JPH::Vec3(v2.mPosition.x, v2.mPosition.y, v2.mPosition.z);

        glm::vec3 a(static_cast<float>(wp0.GetX()), static_cast<float>(wp0.GetY()), static_cast<float>(wp0.GetZ()));
        glm::vec3 b(static_cast<float>(wp1.GetX()), static_cast<float>(wp1.GetY()), static_cast<float>(wp1.GetZ()));
        glm::vec3 c(static_cast<float>(wp2.GetX()), static_cast<float>(wp2.GetY()), static_cast<float>(wp2.GetZ()));

        glm::vec3 n = glm::cross(b - a, c - a);
        float nlen = glm::length(n);
        n = (nlen > 1e-6f) ? (n / nlen) : glm::vec3(0.0f, 1.0f, 0.0f);

        solid.push_back(pv::Vertex{{a.x, a.y, a.z}, {n.x, n.y, n.z}, {col.r, col.g, col.b, col.a}});
        solid.push_back(pv::Vertex{{b.x, b.y, b.z}, {n.x, n.y, n.z}, {col.r, col.g, col.b, col.a}});
        solid.push_back(pv::Vertex{{c.x, c.y, c.z}, {n.x, n.y, n.z}, {col.r, col.g, col.b, col.a}});
    }
}

void DebugRenderer::DrawText3D(JPH::RVec3Arg inPosition, const std::string_view& inString,
                               JPH::ColorArg inColor, float inHeight) {
    (void)inPosition;
    (void)inString;
    (void)inColor;
    (void)inHeight;
}

void DebugRenderer::setFlags(uint32_t flags) {
    m_flags = flags;
}

uint32_t DebugRenderer::getFlags() const {
    return m_flags;
}

} // namespace pv
