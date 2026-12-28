#include <PhysicsViewer/PhysicsViewer.h>
#include <PhysicsViewer/Scenes.h>
#include <PhysicsViewer/DebugRenderer.h>
#include <PhysicsViewer/Camera.h>
#include <PhysicsViewer/ImGuiOverlay.h>
#include <PhysicsViewer/VulkanRenderer.h>
#include <PhysicsViewer/RenderTypes.h>

#include <Jolt/Jolt.h>
#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollector.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/Physics/Constraints/Constraint.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

// Global Jolt initialization
namespace {
    // Initialize Jolt's global systems
    void InitJoltGlobal() {
        JPH::RegisterDefaultAllocator();
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    }

    void ShutdownJoltGlobal() {
        if (JPH::Factory::sInstance) {
            JPH::UnregisterTypes();
            delete JPH::Factory::sInstance;
            JPH::Factory::sInstance = nullptr;
        }
    }

    // NOTE: Do NOT construct Jolt objects (TempAllocator, JobSystem, etc.) at
    // static-init time. They allocate through JPH::Allocate, which is only valid
    // after JPH::RegisterDefaultAllocator() runs inside pv_create(). The actual
    // allocator/job system are per-instance members created in initSystem().
}

struct PVViewer {
    std::unique_ptr<JPH::PhysicsSystem> system;
    std::unique_ptr<JPH::TempAllocatorImpl> tempAlloc;
    std::unique_ptr<JPH::JobSystemThreadPool> jobSystem;
    std::unique_ptr<pv::DebugRenderer> debugRenderer;
    Camera camera;
    std::unique_ptr<VulkanRenderer> renderer;
    std::unique_ptr<ImGuiOverlay> overlay;
    GLFWwindow* window = nullptr;
    SceneId currentScene = SceneId::MIXED_PRIMITIVES;
    float timeScale = 1.0f;
    bool paused = false;
    uint32_t showFlags = (uint32_t)(SOLID | GRID);
    PVStats stats{};
    std::string lastError;
    double simTime = 0.0;
    struct BPLI : public JPH::BroadPhaseLayerInterface {
        JPH::BroadPhaseLayer m[2];
        BPLI(){ m[0]=JPH::BroadPhaseLayer(0); m[1]=JPH::BroadPhaseLayer(1); }
        uint GetNumBroadPhaseLayers() const override { return 2; }
        JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer l) const override { return m[l]; }
        const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer) const { return "L"; }
    } bpli;
    struct OVPF : public JPH::ObjectLayerPairFilter {
        bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
            if (a==0 && b==1) return true;
            if (a==1 && b==0) return true;
            if (a==1 && b==1) return true;
            return false;
        }
    } ovpf;
    struct OVBPF : public JPH::ObjectVsBroadPhaseLayerFilter {
        bool ShouldCollide(JPH::ObjectLayer a, JPH::BroadPhaseLayer b) const override {
            if (a==0) return (JPH::BroadPhaseLayer::Type)b==1;
            return true;
        }
    } ovbpf;
    struct CL : public JPH::ContactListener {
        struct Contact { JPH::RVec3 point; JPH::Vec3 normal; };
        std::vector<Contact> contacts;
        int count = 0;
        void OnContactAdded(const JPH::Body&, const JPH::Body&, const JPH::ContactManifold& m, JPH::ContactSettings&) override {
            count++;
            for (size_t i=0;i<m.mRelativeContactPointsOn1.size() && i<4;++i){
                if (contacts.size()<256){ Contact c; c.point=m.mBaseOffset+m.mRelativeContactPointsOn1[i]; c.normal=m.mWorldSpaceNormal; contacts.push_back(c);}
            }
        }
        void OnContactPersisted(const JPH::Body&, const JPH::Body&, const JPH::ContactManifold& m, JPH::ContactSettings&) override { (void)m; count++; }
        void reset(){ contacts.clear(); count=0; }
    } contactListener;
};

static PVViewer* initSystem(PVViewer* v, float gravity) {
    v->system.reset(new JPH::PhysicsSystem());
    v->system->Init(4096, 0, 16384, 8192, v->bpli, v->ovbpf, v->ovpf);
    v->system->SetGravity(JPH::Vec3(0, gravity, 0));
    // More solver iterations + smaller slop so soft bodies drape on top of rigid
    // bodies instead of clipping through them.
    {
        JPH::PhysicsSettings ps = v->system->GetPhysicsSettings();
        ps.mNumVelocitySteps = 10;
        ps.mNumPositionSteps = 6;
        ps.mPenetrationSlop = 0.002f;
        ps.mSpeculativeContactDistance = 0.001f; // tighten allowed contact penetration
        ps.mBaumgarte = 0.2f;
        v->system->SetPhysicsSettings(ps);
    }
    v->system->SetContactListener(&v->contactListener);
    v->tempAlloc.reset(new JPH::TempAllocatorImpl(16*1024*1024));
    v->jobSystem.reset(new JPH::JobSystemThreadPool(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, 4));
    // Destroy any previous renderer first so JPH::DebugRenderer::sInstance is
    // cleared (by the base destructor) before the new instance's constructor
    // asserts that sInstance == nullptr. initSystem runs more than once
    // (pv_create, then pv_load_scene), so this must be reset each time.
    v->debugRenderer.reset();
    v->debugRenderer = std::make_unique<pv::DebugRenderer>();
    v->contactListener.reset();
    return v;
}

extern "C" PVViewer* pv_create(void) {
    static bool inited = false;
    if (!inited) {
        InitJoltGlobal();
        inited = true;
    }
    PVViewer* v = new PVViewer();
    initSystem(v, -9.81f);
    v->currentScene = SceneId::MIXED_PRIMITIVES;
    BuildScene(v->currentScene, *v->system, -9.81f);
    v->system->OptimizeBroadPhase();
    v->camera.Focus(glm::vec3(0,1.5f,0), 12.0f);
    return v;
}

extern "C" void pv_destroy(PVViewer* v) {
    if (!v) return;
    pv_shutdown_graphics(v);
    v->system.reset();
    v->debugRenderer.reset();
    v->tempAlloc.reset();
    v->jobSystem.reset();
    delete v;
    // Jolt shutdown is handled globally - no need to clean up here
}

extern "C" int pv_load_scene(PVViewer* v, const char* name) {
    if (!v || !name) return 0;
    SceneId sid = SceneId::MIXED_PRIMITIVES;
    bool found = false;
    for (uint32_t i = 0; i < SceneInfoCount(); ++i) {
        if (std::string(SceneInfos()[i].name) == name) { sid = SceneInfos()[i].id; found = true; break; }
    }
    if (!found) {
        char* end = nullptr;
        long idx = std::strtol(name, &end, 10);
        if (end != name && idx >= 0 && idx < (long)SceneId::COUNT) { sid = (SceneId)idx; found = true; }
    }
    if (!found) return 0;
    initSystem(v, -9.81f);
    v->currentScene = sid;
    BuildScene(sid, *v->system, -9.81f);
    v->system->OptimizeBroadPhase();
    v->simTime = 0.0;
    v->contactListener.reset();
    if (v->overlay) v->overlay->sceneIndex = (int)sid;
    return 1;
}

extern "C" uint32_t pv_scene_count(void) { return SceneInfoCount(); }
extern "C" const char* pv_scene_name(uint32_t index) {
    if (index >= SceneInfoCount()) return "";
    return SceneInfos()[index].name;
}
extern "C" void pv_reset(PVViewer* v) {
    if (!v) return;
    pv_load_scene(v, SceneName(v->currentScene));
}

extern "C" void pv_set_time_scale(PVViewer* v, float s) { if (v) v->timeScale = s; }
extern "C" float pv_get_time_scale(PVViewer* v) { return v ? v->timeScale : 1.0f; }
extern "C" void pv_set_paused(PVViewer* v, int p) { if (v) v->paused = (p != 0); }
extern "C" int pv_get_paused(PVViewer* v) { return v ? (v->paused ? 1 : 0) : 0; }

extern "C" uint32_t pv_get_body_count(PVViewer* v) {
    if (!v || !v->system) return 0;
    return v->system->GetNumBodies();
}

extern "C" uint32_t pv_get_body_snapshots(PVViewer* v, PVBodySnapshot* snaps, uint32_t maxc) {
    if (!v || !v->system || !snaps) return 0;
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    uint32_t n = 0;
    for (uint32_t i = 0; i < 4096 && n < maxc; ++i) {
        JPH::BodyID id(i);
        if (!bi.IsAdded(id)) continue;
        JPH::RVec3 p = bi.GetCenterOfMassPosition(id);
        JPH::Quat r = bi.GetRotation(id);
        snaps[n].id = i;
        snaps[n].position.x = (float)p.GetX(); snaps[n].position.y = (float)p.GetY(); snaps[n].position.z = (float)p.GetZ();
        snaps[n].rotation.x = r.GetX(); snaps[n].rotation.y = r.GetY(); snaps[n].rotation.z = r.GetZ(); snaps[n].rotation.w = r.GetW();
        ++n;
    }
    return n;
}

extern "C" void pv_get_stats(PVViewer* v, PVStats* s) { if (v && s) *s = v->stats; }

extern "C" void pv_set_show_flags(PVViewer* v, uint32_t f) {
    if (!v) return;
    v->showFlags = f;
    if (v->debugRenderer) v->debugRenderer->setFlags(f);
    if (v->overlay) v->overlay->showFlags = f;
}
extern "C" uint32_t pv_get_show_flags(PVViewer* v) { return v ? v->showFlags : 0; }

extern "C" void pv_camera_orbit(PVViewer* v, float yaw, float pitch, float distance) {
    if (!v) return;
    if (distance != 0.0f) v->camera.Focus(v->camera.Target(), distance);
    v->camera.Orbit(yaw, pitch);
}
extern "C" void pv_camera_fly(PVViewer* v, float forward, float right, float up) {
    if (v) v->camera.FreeFly(forward, right, up);
}
extern "C" void pv_camera_zoom(PVViewer* v, float delta) { if (v) v->camera.Zoom(delta); }
extern "C" void pv_camera_focus_body(PVViewer* v, uint32_t body_id) {
    if (!v || !v->system) return;
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    JPH::BodyID id(body_id);
    if (!bi.IsAdded(id)) return;
    JPH::RVec3 p = bi.GetCenterOfMassPosition(id);
    v->camera.Focus(glm::vec3((float)p.GetX(), (float)p.GetY(), (float)p.GetZ()), 6.0f);
}
extern "C" void pv_camera_view_matrix(PVViewer* v, PVMat44* out) {
    if (!v || !out) return;
    glm::mat4 m = v->camera.ViewMatrix();
    std::memcpy(out->m, glm::value_ptr(m), 64);
}
extern "C" void pv_camera_projection_matrix(PVViewer* v, PVMat44* out) {
    if (!v || !out) return;
    float aspect = 16.0f/9.0f;
    if (v->renderer) aspect = (float)v->renderer->width() / (float)v->renderer->height();
    if (aspect <= 0) aspect = 16.0f/9.0f;
    glm::mat4 m = v->camera.ProjectionMatrix(aspect);
    std::memcpy(out->m, glm::value_ptr(m), 64);
}

extern "C" int pv_raycast(PVViewer* v, float ox, float oy, float oz, float dx, float dy, float dz,
                          uint32_t* out_body_id, float* out_hit_t, PVVec3* out_hit_pos, PVVec3* out_hit_normal) {
    if (!v || !v->system) return 0;
    glm::vec3 d(dx,dy,dz);
    float len = glm::length(d);
    if (len < 1e-6f) return 0;
    d /= len;
    JPH::RRayCast ray(JPH::RVec3(ox,oy,oz), JPH::Vec3(d.x*len, d.y*len, d.z*len));
    JPH::RayCastResult hit;
    bool hadHit = v->system->GetNarrowPhaseQuery().CastRay(ray, hit);
    if (!hadHit) return 0;
    if (out_body_id) *out_body_id = hit.mBodyID.GetIndex();
    if (out_hit_t) *out_hit_t = hit.mFraction * len;
    JPH::RVec3 hp = ray.mOrigin + ray.mDirection * hit.mFraction;
    if (out_hit_pos) { out_hit_pos->x = (float)hp.GetX(); out_hit_pos->y = (float)hp.GetY(); out_hit_pos->z = (float)hp.GetZ(); }
    if (out_hit_normal) { out_hit_normal->x = 0; out_hit_normal->y = 1; out_hit_normal->z = 0; }
    return 1;
}

extern "C" void pv_apply_impulse(PVViewer* v, uint32_t body_id, float ix, float iy, float iz) {
    if (!v || !v->system) return;
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    JPH::BodyID id(body_id);
    if (!bi.IsAdded(id)) return;
    bi.AddImpulse(id, JPH::Vec3(ix,iy,iz));
}

extern "C" void pv_step(PVViewer* v, float dt) {
    if (!v || !v->system) return;
    auto t0 = std::chrono::steady_clock::now();
    v->contactListener.reset();
    if (!v->paused) {
        v->system->Update(dt * v->timeScale, 2, v->tempAlloc.get(), v->jobSystem.get());
        v->simTime += dt * v->timeScale;
    }
    auto t1 = std::chrono::steady_clock::now();
    float ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
    v->stats.step_time_ms = ms;
    float instFps = (ms > 0) ? (1000.0f / ms) : 60.0f;
    v->stats.fps = v->stats.fps * 0.9f + instFps * 0.1f;
    if (v->stats.fps == 0) v->stats.fps = 60.0f;
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    uint32_t active = 0, sleeping = 0;
    for (uint32_t i = 0; i < 4096; ++i) {
        JPH::BodyID id(i);
        if (!bi.IsAdded(id)) continue;
        if (bi.IsActive(id)) active++; else sleeping++;
    }
    v->stats.active_bodies = active;
    v->stats.sleeping_bodies = sleeping;
    v->stats.broadphase_pairs = (active > 1) ? (active * (active - 1) / 2) : 0;
    v->stats.narrowphase_contacts = (uint32_t)v->contactListener.count;
}

extern "C" int pv_init_graphics(PVViewer* v, int headless, int width, int height) {
    if (!v) return 0;
    if (v->renderer) return 1;
    if (!headless) {
        if (!glfwInit()) { v->lastError = "glfwInit failed"; return 0; }
        glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        v->window = glfwCreateWindow(width > 0 ? width : 1280, height > 0 ? height : 720, "jolt_viewer", nullptr, nullptr);
        if (!v->window) { v->lastError = "glfwCreateWindow failed"; return 0; }
    }
    v->renderer = std::make_unique<VulkanRenderer>();
    if (!v->renderer->Init(v->window, headless != 0, width > 0 ? width : 1280, height > 0 ? height : 720)) {
        v->lastError = "VulkanRenderer::Init failed"; v->renderer.reset(); return 0;
    }
    v->overlay = std::make_unique<ImGuiOverlay>();
    v->overlay->headless = (headless != 0);
    if (!v->overlay->Init(v->window, v->renderer->device(), v->renderer->renderPass(), VK_SAMPLE_COUNT_1_BIT, 2)) {
        v->lastError = "ImGuiOverlay::Init failed"; v->overlay.reset(); return 0;
    }
    v->overlay->sceneIndex = (int)v->currentScene;
    v->overlay->showFlags = v->showFlags;
    return 1;
}

extern "C" void pv_shutdown_graphics(PVViewer* v) {
    if (!v) return;
    if (v->overlay) { v->overlay->Shutdown(); v->overlay.reset(); }
    if (v->renderer) { v->renderer->Shutdown(); v->renderer.reset(); }
    if (v->window) { glfwDestroyWindow(v->window); v->window = nullptr; glfwTerminate(); }
}

extern "C" int pv_render_frame(PVViewer* v) {
    if (!v || !v->renderer || !v->overlay || !v->system) return 0;
    v->debugRenderer->clear();
    float aspect = (float)v->renderer->width() / (float)v->renderer->height();
    if (aspect <= 0) aspect = 16.0f/9.0f;
    v->camera.setAspect(aspect);
    if (v->showFlags & GRID) {
        for (int i = -10; i <= 10; ++i) {
            v->debugRenderer->addLine(glm::vec3((float)i, 0, -10), glm::vec3((float)i, 0, 10), glm::vec4(0.3f,0.3f,0.3f,1));
            v->debugRenderer->addLine(glm::vec3(-10, 0, (float)i), glm::vec3(10, 0, (float)i), glm::vec4(0.3f,0.3f,0.3f,1));
        }
        v->debugRenderer->addLine(glm::vec3(0,0,0), glm::vec3(5,0,0), glm::vec4(1,0,0,1));
        v->debugRenderer->addLine(glm::vec3(0,0,0), glm::vec3(0,0,5), glm::vec4(0,0,1,1));
    }
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    // Enumerate the actual added body IDs. BodyID(i) with a zero serial does not
    // match real bodies (index+serial encoding), so IsAdded(BodyID(i)) was always
    // false and nothing was ever drawn.
    JPH::BodyIDVector bodyIds;
    v->system->GetBodies(bodyIds);
    // Distinct color per body so the scene reads clearly instead of a wall of green.
    static const JPH::Color sPalette[] = {
        JPH::Color(230, 90, 70),   // coral red
        JPH::Color(90, 160, 230),  // sky blue
        JPH::Color(240, 190, 70),  // amber
        JPH::Color(120, 200, 120), // soft green
        JPH::Color(200, 120, 220), // violet
        JPH::Color(90, 210, 200),  // teal
        JPH::Color(235, 140, 90),  // orange
        JPH::Color(150, 170, 240), // periwinkle
    };
    const size_t sPaletteN = sizeof(sPalette) / sizeof(sPalette[0]);
    size_t bodyColorIdx = 0;
    for (const JPH::BodyID &id : bodyIds) {
        JPH::RMat44 t = bi.GetWorldTransform(id);
        JPH::Vec3 scale(1,1,1);
        auto shapeRef = bi.GetShape(id);
        const JPH::Shape* shape = shapeRef.GetPtr();
        if (!shape) continue;
        // The ground (large static body) stays a neutral gray; everything else cycles the palette.
        JPH::Color c = (shape->GetSubType() == JPH::EShapeSubType::Box && bi.GetMotionType(id) == JPH::EMotionType::Static)
                           ? JPH::Color(120, 120, 130)
                           : sPalette[bodyColorIdx % sPaletteN];
        bodyColorIdx++;
        if (v->showFlags & SOLID) {
            shape->Draw(v->debugRenderer.get(), t, scale, c, false, false);
        }
        if (v->showFlags & WIREFRAME) {
            shape->Draw(v->debugRenderer.get(), t, scale, c, false, true);
        }
        JPH::AABox b = shape->GetWorldSpaceBounds(t, scale);
        // Soft contact shadow on the ground under each (non-ground) body.
        bool isGround = (shape->GetSubType() == JPH::EShapeSubType::Box && bi.GetMotionType(id) == JPH::EMotionType::Static);
        if (!isGround) {
            float cx = (b.mMin.GetX() + b.mMax.GetX()) * 0.5f;
            float cz = (b.mMin.GetZ() + b.mMax.GetZ()) * 0.5f;
            float hx = (b.mMax.GetX() - b.mMin.GetX()) * 0.5f * 0.85f;
            float hz = (b.mMax.GetZ() - b.mMin.GetZ()) * 0.5f * 0.85f;
            float y = 0.02f;
            glm::vec4 sc(0.0f, 0.0f, 0.0f, 0.30f);
            glm::vec3 p0(cx - hx, y, cz - hz), p1(cx + hx, y, cz - hz);
            glm::vec3 p2(cx + hx, y, cz + hz), p3(cx - hx, y, cz + hz);
            v->debugRenderer->addTriangle(p0, p1, p2, sc);
            v->debugRenderer->addTriangle(p0, p2, p3, sc);
        }
        if (v->showFlags & AABB) {
            v->debugRenderer->addAABB(glm::vec3(b.mMin.GetX(), b.mMin.GetY(), b.mMin.GetZ()),
                                      glm::vec3(b.mMax.GetX(), b.mMax.GetY(), b.mMax.GetZ()),
                                      glm::vec4(1,1,0,1));
        }
        if (v->showFlags & COM) {
            JPH::RVec3 com = bi.GetCenterOfMassPosition(id);
            glm::vec3 p((float)com.GetX(), (float)com.GetY(), (float)com.GetZ());
            v->debugRenderer->addLine(p, p + glm::vec3(0.1f,0,0), glm::vec4(1,0,0,1));
            v->debugRenderer->addLine(p, p + glm::vec3(0,0.1f,0), glm::vec4(0,1,0,1));
            v->debugRenderer->addLine(p, p + glm::vec3(0,0,0.1f), glm::vec4(0,0,1,1));
        }
        if (v->showFlags & VELOCITY) {
            JPH::RVec3 com = bi.GetCenterOfMassPosition(id);
            JPH::Vec3 vel = bi.GetLinearVelocity(id);
            glm::vec3 p((float)com.GetX(), (float)com.GetY(), (float)com.GetZ());
            glm::vec3 v2(vel.GetX(), vel.GetY(), vel.GetZ());
            if (glm::length(v2) > 1e-3f) v->debugRenderer->addArrow(p, p + v2 * 0.2f, glm::vec4(0,1,1,1));
        }
    }
    if (v->showFlags & CONSTRAINTS) {
        for (const auto& cp : SceneConstraintPairs()) {
            JPH::BodyInterface& bi2 = v->system->GetBodyInterface();
            if (!bi2.IsAdded(JPH::BodyID(cp.bodyA)) || !bi2.IsAdded(JPH::BodyID(cp.bodyB))) continue;
            JPH::RVec3 pa = bi2.GetCenterOfMassPosition(JPH::BodyID(cp.bodyA));
            JPH::RVec3 pb = bi2.GetCenterOfMassPosition(JPH::BodyID(cp.bodyB));
            v->debugRenderer->addLine(glm::vec3((float)pa.GetX(),(float)pa.GetY(),(float)pa.GetZ()),
                                      glm::vec3((float)pb.GetX(),(float)pb.GetY(),(float)pb.GetZ()),
                                      glm::vec4(1,0,1,1));
        }
    }
    if (v->showFlags & CONTACTS) {
        for (auto& c : v->contactListener.contacts) {
            glm::vec3 p((float)c.point.GetX(), (float)c.point.GetY(), (float)c.point.GetZ());
            v->debugRenderer->addLine(p, p + glm::vec3(0.05f,0,0), glm::vec4(1,1,0,1));
            v->debugRenderer->addLine(p, p - glm::vec3(0.05f,0,0), glm::vec4(1,1,0,1));
            v->debugRenderer->addLine(p, p + glm::vec3(0,0.05f,0), glm::vec4(1,1,0,1));
            v->debugRenderer->addLine(p, p - glm::vec3(0,0.05f,0), glm::vec4(1,1,0,1));
        }
    }
    if (v->showFlags & NORMALS) {
        for (auto& c : v->contactListener.contacts) {
            glm::vec3 p((float)c.point.GetX(), (float)c.point.GetY(), (float)c.point.GetZ());
            glm::vec3 n(c.normal.GetX(), c.normal.GetY(), c.normal.GetZ());
            v->debugRenderer->addArrow(p, p + n * 0.3f, glm::vec4(1,0.5f,0,1));
        }
    }

    pv::FrameGeometry geo{};
    geo.solid = v->debugRenderer->solid.data();
    geo.solidCount = (uint32_t)v->debugRenderer->solid.size();
    geo.lines = v->debugRenderer->lines.data();
    geo.lineCount = (uint32_t)v->debugRenderer->lines.size();
    glm::mat4 vm = v->camera.ViewMatrix();
    glm::mat4 pm = v->camera.ProjectionMatrix(aspect);
    std::memcpy(geo.view, glm::value_ptr(vm), 64);
    std::memcpy(geo.proj, glm::value_ptr(pm), 64);
    geo.flags = v->showFlags;
    geo.width = (uint32_t)v->renderer->width();
    geo.height = (uint32_t)v->renderer->height();
    geo.time = (float)v->simTime;

    auto t0 = std::chrono::steady_clock::now();
    v->overlay->NewFrame();
    v->overlay->BuildUI(v->stats.step_time_ms, v->stats.render_time_ms, v->stats.fps, v->stats.active_bodies, v->stats.sleeping_bodies);
    ImGui::Render();
    const void* dd = ImGui::GetDrawData();
    bool ok = v->renderer->DrawFrame(&geo, dd);
    v->overlay->Render((ImDrawData*)dd);
    auto t1 = std::chrono::steady_clock::now();
    v->stats.render_time_ms = std::chrono::duration<float, std::milli>(t1 - t0).count();

    v->paused = v->overlay->playPause;
    v->timeScale = v->overlay->timeScale;
    v->showFlags = v->overlay->showFlags;
    if (v->overlay->sceneIndex != (int)v->currentScene) {
        pv_load_scene(v, SceneName((SceneId)v->overlay->sceneIndex));
    }
    if (v->overlay->resetRequested) { pv_reset(v); v->overlay->resetRequested = false; }
    if (v->overlay->stepRequested) { pv_step(v, 1.0f/60.0f); v->overlay->stepRequested = false; }
    if (v->overlay->quitRequested && v->window) glfwSetWindowShouldClose(v->window, GLFW_TRUE);

    return ok ? 1 : 0;
}

extern "C" int pv_dump_png(PVViewer* v, const char* path) {
    if (!v || !v->renderer || !path) return 0;
    v->renderer->DumpPNG(path);
    return 1;
}
extern "C" void pv_resize(PVViewer* v, int w, int h) {
    if (!v) return;
    if (v->renderer) v->renderer->Resize(w, h);
}
extern "C" int pv_window_should_close(PVViewer* v) {
    if (!v) return 1;
    if (v->overlay && v->overlay->quitRequested) return 1;
    if (v->window && glfwWindowShouldClose(v->window)) return 1;
    return 0;
}
extern "C" void pv_window_poll_events(PVViewer* v) {
    if (!v || !v->window) return;
    glfwPollEvents();
    double mx, my; glfwGetCursorPos(v->window, &mx, &my);
    static double lastX = 0, lastY = 0;
    static bool first = true;
    if (first) { lastX = mx; lastY = my; first = false; }
    double dx = mx - lastX; double dy = my - lastY; lastX = mx; lastY = my;
    ImGuiIO& io = ImGui::GetIO();
    bool captureMouse = ImGui::GetCurrentContext() != nullptr && io.WantCaptureMouse;
    bool captureKb = ImGui::GetCurrentContext() != nullptr && io.WantCaptureKeyboard;
    if (glfwGetMouseButton(v->window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS && !captureMouse) {
        v->camera.Orbit((float)dx * 0.5f, (float)dy * 0.5f);
    }
    float fwd=0, right=0, up=0;
    if (!captureKb) {
        if (glfwGetKey(v->window, GLFW_KEY_W) == GLFW_PRESS) fwd += 1;
        if (glfwGetKey(v->window, GLFW_KEY_S) == GLFW_PRESS) fwd -= 1;
        if (glfwGetKey(v->window, GLFW_KEY_D) == GLFW_PRESS) right += 1;
        if (glfwGetKey(v->window, GLFW_KEY_A) == GLFW_PRESS) right -= 1;
        if (glfwGetKey(v->window, GLFW_KEY_E) == GLFW_PRESS) up += 1;
        if (glfwGetKey(v->window, GLFW_KEY_Q) == GLFW_PRESS) up -= 1;
        if (glfwGetKey(v->window, GLFW_KEY_ESCAPE) == GLFW_PRESS) glfwSetWindowShouldClose(v->window, GLFW_TRUE);
    }
    v->camera.FreeFly(fwd, right, up);
    int w,h; glfwGetFramebufferSize(v->window, &w, &h);
    if (w != v->renderer->width() || h != v->renderer->height()) {
        pv_resize(v, w, h);
    }
}
extern "C" const char* pv_last_error(PVViewer* v) {
    if (!v) return "";
    return v->lastError.c_str();
}
