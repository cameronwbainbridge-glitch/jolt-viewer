#ifndef PV_DEBUG_RENDERER_H
#define PV_DEBUG_RENDERER_H

/* Jolt's DebugRenderer is opt-in: JPH_DEBUG_RENDERER must be defined before
 * its header is included. Pull the Jolt umbrella header when available so all
 * math/core types (RVec3Arg, ColorArg, RMat44Arg, Triangle, Vertex, ...) are
 * available; otherwise fall back to JoltFallback.h for a consistent namespace. */
#ifndef JPH_DEBUG_RENDERER
#define JPH_DEBUG_RENDERER
#endif
#if defined(PV_HAVE_JOLT)
#include <Jolt/Jolt.h>
#include <Jolt/Renderer/DebugRenderer.h>
#else
#include <PhysicsViewer/JoltFallback.h>
#endif

#include "RenderTypes.h"

#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace pv {

/* Minimal debug renderer implementation skeleton.
 *
 * Overrides the pure virtual functions of JPH::DebugRenderer:
 *  DrawLine, DrawTriangle, CreateTriangleBatch (x2), DrawGeometry, DrawText3D.
 *
 * Bodies are empty in this skeleton; later workers fill in the Vulkan
 * triangle/text rendering here.
 */
class DebugRenderer : public JPH::DebugRenderer
{
public:
	DebugRenderer();
	~DebugRenderer() override;

	void DrawLine(JPH::RVec3Arg inFrom, JPH::RVec3Arg inTo, JPH::ColorArg inColor) override;

	void DrawTriangle(JPH::RVec3Arg inV1, JPH::RVec3Arg inV2, JPH::RVec3Arg inV3,
					  JPH::ColorArg inColor,
					  JPH::DebugRenderer::ECastShadow inCastShadow = JPH::DebugRenderer::ECastShadow::Off) override;

	JPH::DebugRenderer::Batch CreateTriangleBatch(const JPH::DebugRenderer::Triangle* inTriangles, int inTriangleCount) override;

	JPH::DebugRenderer::Batch CreateTriangleBatch(const JPH::DebugRenderer::Vertex* inVertices, int inVertexCount,
										  const uint32_t* inIndices, int inIndexCount) override;

	void DrawGeometry(JPH::RMat44Arg inModelMatrix, const JPH::AABox& inWorldSpaceBounds, float inLODScaleSq,
					  JPH::ColorArg inModelColor,
					  const JPH::DebugRenderer::GeometryRef& inGeometry,
					  JPH::DebugRenderer::ECullMode inCullMode = JPH::DebugRenderer::ECullMode::CullBackFace,
					  JPH::DebugRenderer::ECastShadow inCastShadow = JPH::DebugRenderer::ECastShadow::On,
					  JPH::DebugRenderer::EDrawMode inDrawMode = JPH::DebugRenderer::EDrawMode::Solid) override;

	void DrawText3D(JPH::RVec3Arg inPosition, const std::string_view& inString,
					JPH::ColorArg inColor = JPH::Color::sWhite, float inHeight = 0.5f) override;

	/* Accumulated geometry for the current frame. */
	std::vector<pv::Vertex> solid;
	std::vector<pv::Vertex> lines;

	void clear();
	void addLine(const glm::vec3 &a, const glm::vec3 &b, const glm::vec4 &color);
	void addTriangle(const glm::vec3 &a, const glm::vec3 &b, const glm::vec3 &c, const glm::vec4 &color);
	void addAABB(const glm::vec3 &min, const glm::vec3 &max, const glm::vec4 &color);
	void addArrow(const glm::vec3 &from, const glm::vec3 &to, const glm::vec4 &color);

	bool m_recordSolids = true;
	bool m_recordLines = true;

	void setFlags(uint32_t flags);
	uint32_t getFlags() const;

private:
	uint32_t m_flags = 0;
};

} /* namespace pv */

#endif /* PV_DEBUG_RENDERER_H */
