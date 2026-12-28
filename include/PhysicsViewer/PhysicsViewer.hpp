#ifndef PV_PHYSICS_VIEWER_HPP
#define PV_PHYSICS_VIEWER_HPP

/*
 * PhysicsViewer C++ wrapper.
 *
 * RAII wrapper around the extern "C" ABI declared in PhysicsViewer.h. The
 * constructor creates the viewer (pv_create) and the destructor destroys it
 * (pv_destroy). Copy/move are disabled because a viewer owns a native handle.
 */

#include "PhysicsViewer.h"

#include <cstdint>

namespace PhysicsViewer {

/* Built-in scene identifiers, mirroring Scenes::SceneId. */
enum class Scene : uint32_t {
    MixedPrimitives = 0,
    BoxStack,
    CompoundHull,
    Constraints,
    MeshHeightfield,
    SoftBody,
    Count
};

/* Return the number of scenes. */
inline uint32_t SceneCount() {
    return static_cast<uint32_t>(Scene::Count);
}

/* A viewer instance with RAII lifetime management. */
class PhysicsViewer {
public:
    PhysicsViewer();
    ~PhysicsViewer();

    /* Non-copyable, non-movable. */
    PhysicsViewer(const PhysicsViewer &) = delete;
    PhysicsViewer &operator=(const PhysicsViewer &) = delete;
    PhysicsViewer(PhysicsViewer &&) = delete;
    PhysicsViewer &operator=(PhysicsViewer &&) = delete;

    /*-------------------------------------------------------------------------
     * Scenes
     *-----------------------------------------------------------------------*/
    bool loadScene(Scene scene);
    bool loadSceneByName(const char* name);
    uint32_t sceneCount() const;
    const char *sceneName(uint32_t index) const;
    void reset();

    /*-------------------------------------------------------------------------
     * Time control
     *-----------------------------------------------------------------------*/
    void setTimeScale(float scale);
    float getTimeScale() const;
    void step(float dt);
    void setPaused(bool paused);
    bool getPaused() const;

    /*-------------------------------------------------------------------------
     * Bodies
     *-----------------------------------------------------------------------*/
    uint32_t getBodyCount() const;
    uint32_t getBodySnapshots(PVBodySnapshot *out, uint32_t max_count) const;

    /*-------------------------------------------------------------------------
     * Stats / draw flags
     *-----------------------------------------------------------------------*/
    void getStats(PVStats *out) const;
    void setShowFlags(uint32_t flags);
    uint32_t getShowFlags() const;

    /*-------------------------------------------------------------------------
     * Camera
     *-----------------------------------------------------------------------*/
    void cameraOrbit(float dx, float dy);
    void cameraFly(float dx, float dy, float dz);
    void cameraZoom(float dz);
    void cameraFocusBody(uint32_t body_index);
    void cameraViewMatrix(PVMat44 *out) const;
    void cameraProjectionMatrix(PVMat44 *out) const;

    /*-------------------------------------------------------------------------
     * Interaction
     *-----------------------------------------------------------------------*/
    bool raycast(float ox, float oy, float oz,
                 float dx, float dy, float dz,
                 uint32_t *out_body_id, PVVec3 *out_hit);
    void applyImpulse(uint32_t body_index, float x, float y, float z);

    /* Graphics. */
    bool initGraphics(bool headless, int w, int h);
    void shutdownGraphics();
    bool renderFrame();
    bool dumpPng(const char* path);
    void resize(int w, int h);
    bool windowShouldClose();
    void pollEvents();

    /* Raw ABI handle (may be null if creation failed). */
    PVViewer *handle() const { return m_viewer; }

    /* True if the viewer was created successfully. */
    bool valid() const { return m_viewer != nullptr; }

private:
    PVViewer *m_viewer;
};

} /* namespace PhysicsViewer */

#endif /* PV_PHYSICS_VIEWER_HPP */
