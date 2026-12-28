#pragma once

// Fallback stand-in for JoltPhysics::DebugRenderer used only when JoltPhysics
// cannot be fetched (e.g. no network). It mirrors the subset of the Jolt
// DebugRenderer virtual interface that DebugRenderer overrides so the viewer
// still compiles against a consistent include path.

#include <cstdint>
#include <string_view>

namespace JPH {

struct Float3 { float x = 0.0f, y = 0.0f, z = 0.0f; };
struct Float2 { float x = 0.0f, y = 0.0f; };
using RVec3 = Float3;
using Vec3 = Float3;
using RVec3Arg = const RVec3&;
using Vec3Arg = const Vec3&;

struct Color {
    float r = 0.0f, g = 0.0f, b = 0.0f, a = 1.0f;
    static inline Color sWhite{ 1.0f, 1.0f, 1.0f, 1.0f };
};
using ColorArg = const Color&;
using string_view = std::string_view;

struct AABox { RVec3 mMin{}; RVec3 mMax{}; };
struct Mat44 { float m[16] = {}; };
using RMat44Arg = const Mat44&;

enum class ECastShadow { On, Off };
enum class ECullMode { CullBackFace, CullFrontFace, Off };
enum class EDrawMode { Solid, Wireframe };

struct RefTargetVirtual {};
template <typename T> struct Ref { T* ptr = nullptr; };
using Batch = Ref<RefTargetVirtual>;
class Geometry;
using GeometryRef = Ref<Geometry>;

struct Vertex { RVec3 mPosition{}; RVec3 mNormal{}; Float2 mUV{}; Color mColor{}; };
struct Triangle { RVec3 mV[3] = {}; Color mColor{}; };

class Geometry {};

class DebugRenderer {
public:
    virtual ~DebugRenderer() = default;

    virtual void DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor) = 0;
    virtual void DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3,
                              ColorArg inColor, ECastShadow inCastShadow = ECastShadow::Off) = 0;
    virtual Batch CreateTriangleBatch(const Triangle* inTriangles, int inTriangleCount) = 0;
    virtual Batch CreateTriangleBatch(const Vertex* inVertices, int inVertexCount,
                                      const uint32_t* inIndices, int inIndexCount) = 0;
    virtual void DrawGeometry(RMat44Arg inModelMatrix, const AABox& inWorldSpaceBounds,
                              float inLODScaleSq, ColorArg inModelColor,
                              const GeometryRef& inGeometry,
                              ECullMode inCullMode = ECullMode::CullBackFace,
                              ECastShadow inCastShadow = ECastShadow::On,
                              EDrawMode inDrawMode = EDrawMode::Solid) = 0;
    virtual void DrawText3D(RVec3Arg inPosition, const string_view& inString,
                            ColorArg inColor = sWhite, float inHeight = 0.5f) = 0;
};

} // namespace JPH
