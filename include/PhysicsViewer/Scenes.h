#ifndef PV_SCENES_H
#define PV_SCENES_H

/*
 * Scene identifiers and configuration.
 */

#include <cstdint>
#include <vector>

namespace JPH { class PhysicsSystem; }

enum class SceneId : uint32_t {
    MIXED_PRIMITIVES = 0,
    BOX_STACK,
    COMPOUND_HULL,
    CONSTRAINTS,
    MESH_HEIGHTFIELD,
    SOFT_BODY,
    COUNT
};

/* Human-readable name of a scene. */
const char *SceneName(SceneId scene);

/* Per-scene configuration. */
struct SceneConfig {
    SceneId scene = SceneId::MIXED_PRIMITIVES;
    uint32_t bodyCount = 0;
    float gravity = -9.81f;
    bool enableSleeping = true;
};

struct PVSceneInfo {
    SceneId id;
    const char *name;
    const char *description;
};

struct PVConstraintPair {
    uint32_t bodyA;
    uint32_t bodyB;
};

const PVSceneInfo *SceneInfos();
uint32_t SceneInfoCount();

void BuildScene(SceneId scene, JPH::PhysicsSystem &system, float gravity);

const std::vector<PVConstraintPair> &SceneConstraintPairs();

#endif /* PV_SCENES_H */
