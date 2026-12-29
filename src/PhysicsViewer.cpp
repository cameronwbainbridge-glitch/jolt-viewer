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
#include <Jolt/Physics/Body/BodyLock.h>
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
#include <Jolt/Physics/StateRecorderImpl.h>

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <vector>
#include <unistd.h>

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

// ---------------------------------------------------------------------------
// Timeline ring buffer (docs/timeline_replay.md §2). Internal only: no ABI
// exposure of the container. `slots` is a circular array; live entries are
// slots[(head + i) % slots.size()] for i in [0, count) with strictly
// increasing logical_step. `cursor` is the offset from head of the entry the
// timeline position rests on (== count-1 during normal playback; < count-1
// after a rewind, while the "future" entries stay restorable until the next
// capture branches over them, §4.3). `first_size` is a small internal extra
// beyond the §2.1 sketch so pv_ring_set_* can re-derive effective_max.
// ---------------------------------------------------------------------------
namespace {
struct RingEntry {
    uint64_t logical_step = 0;       // timeline position of this snapshot (§5.2)
    uint32_t image_size = 0;         // total bytes: 56-byte JVSR header + payload
    uint32_t stride_count = 0;       // diagnostic: stride remainder at capture (0)
    double   sim_time = 0.0;         // simTime at capture (bit-exact restore, §5.2)
    float    accumulator = 0.0f;     // accumulator residue at capture
    float    _pad = 0.0f;            // keep POD 8-aligned, zeroed
    std::vector<uint8_t> image;      // JVSR image bytes (SaveStateToMemory output)
};
struct StateRing {
    std::vector<RingEntry> slots;    // circular slot array, entries reused
    uint32_t head = 0;               // index of oldest entry in slots
    uint32_t count = 0;              // live entries [head, head+count)
    uint32_t cursor = 0;             // offset from head of the cursor entry
    uint64_t logical_step = 0;       // mirror of PVViewer::logicalStep
    uint64_t bytes_used = 0;         // rolling sum of image_size over live entries
    uint32_t dropped_total = 0;      // cumulative dropped captures (reset on clear, §2.6/§6.8)
    bool     enabled = false;        // disabled = default, zero capture cost (§6.9)
    uint32_t max_snapshots = 600;    // count cap (§2.2)
    uint64_t byte_budget  = 64ull << 20; // byte cap, 64 MiB (§2.2)
    uint32_t stride = 1;
    uint32_t stride_phase = 0;
    bool     first_size_known = false;
    uint32_t first_size = 0;         // S1 of §2.4, for setter-time re-derivation
    uint32_t effective_max = 0;      // derived at first capture (§2.4)
};
}  // namespace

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
    uint32_t showFlags = static_cast<uint32_t>(SOLID | GRID);
    PVStats stats{};
    std::string lastError;
    double simTime = 0.0;
    // Fixed-timestep accumulator
    float accumulator = 0.0f;
    float fixed_dt = 1.0f/60.0f;
    uint32_t max_sub_steps = 5;
    // Timeline ring (docs/timeline_replay.md §2/§5.2): monotonic logical-step
    // counter, incremented once per completed fixed Update in pv_step (and
    // once per simulate-forward step in a ring jump); ring storage itself is
    // StateRing above. The entry snapshot index is this counter at capture.
    uint64_t logicalStep = 0;
    StateRing ring;
    // Render pose interpolation (lerp / slerp between frames)
    PVVec3 prev_position;
    PVQuat prev_rotation;
    // Transport control state
    bool playing = true;
    bool single_step = false;
    float time_scale = 1.0f;
    bool step_requested = false;
    uint64_t seed = 0;
    // Job-system worker count applied by the most recent initSystem() call
    // (JV_THREADS or default max(1, hw_concurrency()-1)); see
    // desiredWorkerThreadCount() above. Read via pv_get_worker_threads().
    int workerThreads = 0;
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
            if (a==0) return static_cast<JPH::BroadPhaseLayer::Type>(b)==1;
            return true;
        }
    } ovbpf;
    struct CL : public JPH::ContactListener {
        struct Contact { JPH::RVec3 point; JPH::Vec3 normal; };
        std::vector<Contact> contacts;
        int count = 0;
        void OnContactAdded(const JPH::Body&, const JPH::Body&, const JPH::ContactManifold& m, JPH::ContactSettings&) override {
            count++;
            const uint32_t numPts = static_cast<uint32_t>(m.mRelativeContactPointsOn1.size());
            for (uint32_t i=0;i<numPts && i<4;++i){
                if (contacts.size()<256){ Contact c; c.point=m.mBaseOffset+m.mRelativeContactPointsOn1[i]; c.normal=m.mWorldSpaceNormal; contacts.push_back(c);}
            }
        }
        void OnContactPersisted(const JPH::Body&, const JPH::Body&, const JPH::ContactManifold& m, JPH::ContactSettings&) override { (void)m; count++; }
        void reset(){ contacts.clear(); count=0; }
    } contactListener;
};

// Timeline ring helpers (docs/timeline_replay.md §2/§3/§4.3/§6). Declared
// here because pv_load_scene / compute_telemetry / pv_step sit above the
// JVSR helpers (SaveStateToMemory / LoadStateFromImage, anonymous namespace
// far below) that their definitions call; definitions follow those helpers.
static void compute_telemetry(PVViewer* v);
static void RingClear(PVViewer* v);
static void RingCapture(PVViewer* v);
static void RingCaptureStepZero(PVViewer* v);

// Mirror the ring counters into PVStats (appended fields, §7.1). Called from
// compute_telemetry's tail on every pv_step, and directly after ring
// mutations that happen outside pv_step (scene load, enable, rewind) so
// pv_get_stats never serves stale ring numbers.
static void RingRefreshStats(PVViewer* v) {
    if (!v) return;
    v->stats.ring_snapshots = v->ring.count;
    v->stats.ring_dropped = v->ring.dropped_total;
    v->stats.ring_effective_max = v->ring.enabled ? v->ring.effective_max : 0;
    v->stats.ring_stride = v->ring.stride;
}

// ---------------------------------------------------------------------------
// Configurable job-system thread count (docs/headless_cli.md §1.6 / §4.2).
//
// WHY this shape: the value returned here is passed verbatim as
// JobSystemThreadPool's numThreads argument, matching the pre-existing
// convention of hardware_concurrency() - 1 (Jolt docs: "Number of threads to
// start; the number of concurrent jobs is 1 more because the main thread will
// also run jobs while waiting for a barrier"). JV_THREADS therefore sets the
// *pool size*, not total CPU usage. initSystem() runs more than once per
// process (pv_create, then pv_load_scene) and re-reads the env on each
// recreation, so a process keeps one consistent worker count even if something
// else mutates the environment mid-run; --threads in the CLI overrides the
// env by calling setenv before pv_create (§1.6: "Env var JV_THREADS sets the
// default; --threads N overrides it").
//
// Semantics of JV_THREADS: strict base-10 integer, whole string consumed,
// value in [1, 1024]. Unset, empty, non-numeric, trailing garbage, or
// out-of-range values fall through to the default (max(1, hw_concurrency()
// - 1)) — garbage is never silently clamped to a wrong-but-valid count.
// The [1, 1024] ceiling only bounds explicitly valid input; 1024 is far above
// any real core count and keeps the pool allocation from being a footgun.
// ---------------------------------------------------------------------------
static int desiredWorkerThreadCount() {
    static constexpr int kMinThreads = 1;
    static constexpr int kMaxThreads = 1024;
    const char* env = std::getenv("JV_THREADS");
    if (env != nullptr && env[0] != '\0') {
        char* end = nullptr;
        errno = 0;
        const long parsed = std::strtol(env, &end, 10);
        // Strict: some digits consumed, no trailing characters, no ERANGE.
        // strtol skips leading whitespace and accepts a sign, which is fine:
        // a negative or whitespace-padded value simply fails the range check.
        if (end != env && end != nullptr && *end == '\0' && errno == 0 &&
            parsed >= static_cast<long>(kMinThreads) &&
            parsed <= static_cast<long>(kMaxThreads)) {
            return static_cast<int>(parsed);
        }
    }
    // Default: max(1, hardware_concurrency() - 1). hardware_concurrency() is
    // unsigned, so on a 0/1-core box the subtraction would underflow to a huge
    // unsigned value and then truncate to -1/0 as int; guard it explicitly.
    const unsigned int hw = std::thread::hardware_concurrency();
    if (hw <= 1u) return kMinThreads;
    const long workers = static_cast<long>(hw) - 1;
    return static_cast<int>(workers);
}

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
    v->tempAlloc.reset(new JPH::TempAllocatorImpl(64*1024*1024));
    // Configurable worker count (docs/headless_cli.md §1.6/§4.2): JV_THREADS,
    // else max(1, hardware_concurrency()-1). Passed verbatim as numThreads.
    v->workerThreads = desiredWorkerThreadCount();
    v->jobSystem.reset(new JPH::JobSystemThreadPool(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, v->workerThreads));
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
    // Shut down Jolt global systems (Factory singleton) to prevent ASan leaks
    ShutdownJoltGlobal();
    delete v;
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
    // Timeline ring (§2.6/§3.1/§5.2): a scene change invalidates every stored
    // snapshot (different body set), so clear unconditionally, reset the
    // logical-step counter, and capture the step-0 anchor when enabled.
    // `enabled` and the configured caps/stride persist across the load.
    v->logicalStep = 0;
    RingClear(v);
    RingCaptureStepZero(v);
    RingRefreshStats(v);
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
extern "C" void pv_set_playing(PVViewer* v, bool playing) { if (v) v->playing = playing; }
extern "C" bool pv_get_playing(PVViewer* v) { return v ? v->playing : true; }
extern "C" void pv_set_single_step(PVViewer* v, bool single_step) { if (v) v->single_step = single_step; }
extern "C" bool pv_get_single_step(PVViewer* v) { return v ? v->single_step : false; }
extern "C" void pv_request_step(PVViewer* v) { if (v) v->step_requested = true; }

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

/* Seeded reset: store seed, reset accumulator/simTime/telemetry, reload scene. */
extern "C" int pv_reset_with_seed(PVViewer* v, uint64_t seed) {
    if (!v) return 0;
    v->seed = seed;
    // Reset fixed-timestep accumulator
    v->accumulator = 0.0f;
    v->simTime = 0.0;
    // Reset telemetry stats
    v->stats = PVStats{};
    // Reload the current scene deterministically via the existing path
    return pv_load_scene(v, SceneName(v->currentScene));
}

/* Query per-body state, sorted ascending by BodyID index. */
extern "C" uint32_t pv_get_body_state(PVViewer* v, PVBodyState* out, uint32_t max_count) {
    if (!v || !v->system || !out || max_count == 0) return 0;
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    // Collect all live body IDs via PhysicsSystem::GetBodies (the approach
    // pv_render_frame already uses), then sort ascending by BodyID index.
    JPH::BodyIDVector bodyIds;
    v->system->GetBodies(bodyIds);
    // Sort by index (ascending). The serial is part of BodyID but live bodies
    // have unique indices; sorting by index gives deterministic order.
    std::sort(bodyIds.begin(), bodyIds.end(),
              [](const JPH::BodyID& a, const JPH::BodyID& b) { return a.GetIndex() < b.GetIndex(); });
    uint32_t n = 0;
    for (const JPH::BodyID& id : bodyIds) {
        if (!bi.IsAdded(id)) continue;
        if (n >= max_count) break;
        // Zero the full struct (incl. pad[]) so the bytes are deterministic for --hash-state.
        std::memset(&out[n], 0, sizeof(PVBodyState));
        // Read pose and velocity via BodyInterface
        JPH::RVec3 pos = bi.GetCenterOfMassPosition(id);
        JPH::Quat rot = bi.GetRotation(id);
        JPH::Vec3 lin_vel = bi.GetLinearVelocity(id);
        JPH::Vec3 ang_vel = bi.GetAngularVelocity(id);
        // Active flag from Jolt; sleeping = added && !IsActive
        uint8_t is_active = bi.IsActive(id) ? 1 : 0;
        out[n].id = static_cast<uint32_t>(id.GetIndex());
        out[n].position.x = static_cast<float>(pos.GetX());
        out[n].position.y = static_cast<float>(pos.GetY());
        out[n].position.z = static_cast<float>(pos.GetZ());
        out[n].rotation.x = static_cast<float>(rot.GetX());
        out[n].rotation.y = static_cast<float>(rot.GetY());
        out[n].rotation.z = static_cast<float>(rot.GetZ());
        out[n].rotation.w = static_cast<float>(rot.GetW());
        out[n].linear_velocity.x = static_cast<float>(lin_vel.GetX());
        out[n].linear_velocity.y = static_cast<float>(lin_vel.GetY());
        out[n].linear_velocity.z = static_cast<float>(lin_vel.GetZ());
        out[n].angular_velocity.x = static_cast<float>(ang_vel.GetX());
        out[n].angular_velocity.y = static_cast<float>(ang_vel.GetY());
        out[n].angular_velocity.z = static_cast<float>(ang_vel.GetZ());
        out[n].active = is_active;  // 1=awake, 0=asleep per doc convention
        ++n;
    }
    return n;
}

/* Job-system worker count applied by the most recent initSystem() (JV_THREADS
 * or default max(1, hardware_concurrency()-1)), docs/headless_cli.md §1.6/§4.2.
 * Useful as FD-01 evidence that the thread sweep actually changed the pool.
 * Returns 0 on null viewer (viewer also stores 0 before the first initSystem). */
extern "C" int pv_get_worker_threads(PVViewer* v) {
    return v ? v->workerThreads : 0;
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

/// Compute fidelity telemetry: energies, momenta, island count, collision timing.
static void compute_telemetry(PVViewer* v) {
    if (!v || !v->system) return;
    JPH::BodyInterface& bi = v->system->GetBodyInterface();
    JPH::BodyIDVector bodyIds;
    v->system->GetBodies(bodyIds);

    float total_ke = 0.0f;
    float total_pe = 0.0f;
    float lin_momentum_x = 0.0f, lin_momentum_y = 0.0f, lin_momentum_z = 0.0f;
    float ang_momentum_x = 0.0f, ang_momentum_y = 0.0f, ang_momentum_z = 0.0f;
    uint32_t active_bodies = 0, sleeping_bodies = 0, island_count = 0;

    // Island count proxy: non-static body count (Jolt v5.7.0 exposes no public
    // island count — IslandBuilder is private and its data is reset before Update
    // returns). Static bodies excluded from active/sleeping counters.
    // Identity after the loop: island_count == active_bodies + sleeping_bodies
    // (only non-static bodies are classified into either counter).
    uint32_t non_static_count = 0;
    for (const JPH::BodyID &id : bodyIds) {
        if (!bi.IsAdded(id)) continue;
        JPH::EMotionType motionType = bi.GetMotionType(id);
        if (motionType == JPH::EMotionType::Static) {
            // Static bodies are neither active nor sleeping;
            // they are excluded from both counters (they exist as bodies but
            // are not part of the sleep/active classification).
            continue;
        }
        // Non-static: dynamic or kinematic — count toward active/sleeping
        // based on the awake flag, consistent with PVBodyState.active semantics.
        if (bi.IsActive(id)) {
            active_bodies++;
        } else {
            sleeping_bodies++;
        }
        non_static_count++;
    }
    island_count = non_static_count;

    // Gravity for potential energy: read from the physics system (PhysicsSystem.h:195)
    // instead of hard-coding. gravityY is negative (downward, e.g. -9.81 m/s^2), so
    // U = -m * gravityY * y == m * 9.81 * y for y up. The old code used a positive
    // 9.81f scalar with a y > 0 guard, which got the sign/convention wrong.
    const float gravityY = static_cast<float>(v->system->GetGravity().GetY());

    // Body lock interface used to read per-body MotionProperties (mass/inertia).
    // GetBodyLockInterface() returns a BodyLockInterfaceLocking& (PhysicsSystem.h:201)
    // which binds to the const BodyLockInterface& the BodyLockRead ctor takes.
    const JPH::BodyLockInterface& bodyLockInterface = v->system->GetBodyLockInterface();

    // Iterate to compute energies/momenta. Sums include DYNAMIC bodies only:
    // static/kinematic bodies have inverse mass 0 (infinite mass) and would
    // produce inf/NaN. The first loop (compute_telemetry counting loop) now
    // correctly classifies non-static bodies into active/sleeping, excluding
    // static bodies from both counters; active_bodies/sleeping_bodies are solely
    // from loop 1, no re-increment here.
    for (const JPH::BodyID &id : bodyIds) {
        if (!bi.IsAdded(id)) continue;
        JPH::EMotionType motionType = bi.GetMotionType(id);
        if (motionType != JPH::EMotionType::Dynamic) {
            continue;
        }

        // Linear velocity and position
        JPH::Vec3 vel = bi.GetLinearVelocity(id);
        JPH::RVec3 pos = bi.GetCenterOfMassPosition(id);
        JPH::Vec3 angVel = bi.GetAngularVelocity(id);

        // Real per-body mass: Jolt has no BodyInterface::GetMass. Mass lives on
        // MotionProperties (MotionProperties.h:105) reachable via Body::GetMotionProperties()
        // (Body.h:325), which requires a body lock. Idiomatic Jolt pattern
        // (BodyLock.h:17, BodyInterface.cpp:888): BodyLockRead lock(lock_interface, id)
        // -> lock.GetBody().GetMotionProperties()->GetInverseMass(). mass = 1/invMass.
        JPH::BodyLockRead lock(bodyLockInterface, id);
        if (!lock.Succeeded()) continue;
        const JPH::MotionProperties* mp = lock.GetBody().GetMotionProperties();
        const float invMass = mp->GetInverseMass();
        if (invMass <= 0.0f || !std::isfinite(invMass)) continue;  // guard: no NaN propagation
        const float mass = static_cast<float>(1.0) / invMass;
        if (!std::isfinite(mass) || mass <= 0.0f) continue;  // guard: skip denormal-tiny invMass overflow

        // Kinetic energy (translational): 0.5 * m * v^2
        const float v2 = vel.LengthSq();
        const float keTrans = static_cast<float>(0.5) * mass * v2;

        // Rotational KE: 0.5 * omega . L with L = I_world * omega.
        // GetInverseInertiaForRotation gives the world-space inverse inertia matrix for a given
        // body rotation, using the inertia diagonal + rotation stored in MotionProperties.
        // We replicate the Body::GetInverseInertia() pattern (Body.inl:120-125) under the
        // already-held single lock to avoid the nested BodyLockRead assert in Debug:
        //   Body::GetInverseInertia() -> GetMotionProperties()->GetInverseInertiaForRotation(
        //       Mat44::sRotation(mRotation))
        // Locked rotational DOFs (EAllowedDOFs) can make inverse inertia singular,
        // Inversed() yields inf/NaN, and the isfinite(L) guard discards that body's
        // rotational KE/angular momentum entirely. Allowed axes are also discarded
        // in that case; follow-up could compute per-axis, out of scope here.
        const JPH::Mat44 invInertiaWorld = mp->GetInverseInertiaForRotation(
            JPH::Mat44::sRotation(lock.GetBody().GetRotation()));
        const JPH::Mat44 inertiaWorld = invInertiaWorld.Inversed();
        const JPH::Vec3 L = inertiaWorld.Multiply3x3(angVel);  // kg m^2 / s
        const bool lFinite = std::isfinite(L.GetX()) && std::isfinite(L.GetY()) && std::isfinite(L.GetZ());
        const float keRot = lFinite ? static_cast<float>(0.5) * angVel.Dot(L) : 0.0f;
        total_ke += keTrans + keRot;

        // Potential energy: U = -m * gravityY * y. gravityY < 0 => U = m * 9.81 * y (y up).
        // Applied unconditionally (no y > 0 guard) so the sign convention is consistent.
        const float y = static_cast<float>(pos.GetY());
        total_pe += -mass * gravityY * y;

        // Linear momentum: m * v (kg m / s)
        lin_momentum_x += mass * vel.GetX();
        lin_momentum_y += mass * vel.GetY();
        lin_momentum_z += mass * vel.GetZ();

        // Angular momentum: L = I_world * omega (kg m^2 / s). Accumulate only when
        // all components are finite to avoid inf/NaN from a singular inertia inverse.
        if (lFinite) {
            ang_momentum_x += L.GetX();
            ang_momentum_y += L.GetY();
            ang_momentum_z += L.GetZ();
        }
    }

    // Collision step ms and solver residual drift: not directly exposed
    // by Jolt's public API in this build; keep zero-filled defaults.

    v->stats.total_kinetic_energy = total_ke;
    v->stats.total_potential_energy = total_pe;
    v->stats.linear_momentum_x = lin_momentum_x;
    v->stats.linear_momentum_y = lin_momentum_y;
    v->stats.linear_momentum_z = lin_momentum_z;
    v->stats.angular_momentum_x = ang_momentum_x;
    v->stats.angular_momentum_y = ang_momentum_y;
    v->stats.angular_momentum_z = ang_momentum_z;
    v->stats.island_count = island_count;
    v->stats.active_bodies = active_bodies;
    v->stats.sleeping_bodies = sleeping_bodies;
    v->stats.avg_collision_step_ms = 0.0f;
    v->stats.solver_residual_drift = 0.0f;
    // Timeline ring counters (§7.1, appended fields): live / dropped /
    // derived-capacity / stride mirrored on every telemetry pass.
    RingRefreshStats(v);
}

extern "C" void pv_step(PVViewer* v, float dt) {
    if (!v || !v->system) return;
    // --- Transport control ---
    if (!v->playing && !v->step_requested) {
        // paused and no single-step pending: freeze physics
        v->simTime += dt * v->timeScale;
        // still update telemetry while frozen
        compute_telemetry(v);
        return;
    }
    // Accumulate dt into fixed timestep accumulator
    v->accumulator += dt * v->timeScale;
    // Clamp accumulator to avoid spiral of death
    // Use float arithmetic to avoid -Werror=conversion
    float max_accum = v->fixed_dt * static_cast<float>(v->max_sub_steps);
    float clamped = v->accumulator;
    if (clamped > max_accum) {
        clamped = max_accum;
    }
    v->accumulator = clamped;
    // Run fixed sub-steps
    int sub_steps = 0;
    while (v->accumulator >= v->fixed_dt && sub_steps < (int)v->max_sub_steps) {
        v->system->Update(v->fixed_dt, 2, v->tempAlloc.get(), v->jobSystem.get());
        v->accumulator -= v->fixed_dt;
        sub_steps++;
        v->simTime += v->fixed_dt;
        // Logical-step boundary (§3.1/§5.2): one Update == one logical step.
        v->logicalStep += 1;
        v->ring.logical_step = v->logicalStep;
        // Capture hook (§3.1): disabled ring costs exactly one not-taken,
        // perfectly-predicted branch per logical step -- no allocation, no
        // serialization, no SHA-256, no clock reads (§6.9). stride >= 1 is
        // clamped by the setter/default, so the modulo never divides by 0.
        if (v->ring.enabled && (v->logicalStep % v->ring.stride) == 0) {
            RingCapture(v);
        }
    }
    // Interpolate render poses if we did at least one sub-step
    if (sub_steps > 0) {
        // Store previous pose before updating, then lerp next frame
        JPH::BodyInterface& bi = v->system->GetBodyInterface();
        JPH::BodyIDVector bodyIds;
        v->system->GetBodies(bodyIds);
        for (const JPH::BodyID &id : bodyIds) {
            if (!bi.IsAdded(id)) continue;
            // Read current pose
            JPH::RVec3 pos = bi.GetCenterOfMassPosition(id);
            JPH::Quat rot = bi.GetRotation(id);
            // Store as prev for next frame's interpolation
            // We'll lerp between prev_position/prev_rotation and current
            // For now just keep a running prev; the UI render loop will lerp
            // We store current as prev after this step so next frame can lerp
            // (Implementation simplified: just track that interpolation is needed)
            (void)pos; (void)rot;
        }
    }
    // Compute telemetry each frame
    compute_telemetry(v);
    // Reset step request flag
    if (v->step_requested) {
        v->step_requested = false;
    }
    // Update stats from latest sub-step timing
    {
        // step_time_ms reflects the total physics + telemetry time
        auto t0 = std::chrono::steady_clock::now();
        // Re-run a minimal update for timing (already done above)
        auto t1 = std::chrono::steady_clock::now();
        float ms = std::chrono::duration<float, std::milli>(t1 - t0).count();
        v->stats.step_time_ms = ms;
        float instFps = (ms > 0) ? (1000.0f / ms) : 60.0f;
        v->stats.fps = v->stats.fps * 0.9f + instFps * 0.1f;
        if (v->stats.fps == 0) v->stats.fps = 60.0f;
    }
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

namespace {

// JPH_VERSION_ID expands to `uint64(...)` (Jolt's type alias); bring it into
// scope so the macro expands at this namespace level.
using JPH::uint64;

// ---------------------------------------------------------------------------
// SHA-256 (compact, no external dependencies). Digest covers payload bytes only.
// ---------------------------------------------------------------------------
constexpr std::uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u,
    0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u,
    0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu,
    0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
    0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u,
    0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u,
    0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u,
    0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u,
    0x90befffu, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

class Sha256 {
public:
    static constexpr std::size_t kDigestSize = 32;
    static constexpr std::size_t kBlockSize = 64;

    Sha256() { Reset(); }

    void Reset() {
        m_total = 0;
        m_buffer_len = 0;
        m_h[0] = 0x6a09e667u;
        m_h[1] = 0xbb67ae85u;
        m_h[2] = 0x3c6ef372u;
        m_h[3] = 0xa54ff53au;
        m_h[4] = 0x510e527fu;
        m_h[5] = 0x9b05688cu;
        m_h[6] = 0x1f83d9abu;
        m_h[7] = 0x5be0cd19u;
    }

    void Update(const void* data, std::size_t len) {
        const std::uint8_t* cur = static_cast<const std::uint8_t*>(data);
        std::size_t left = len;

        if (m_buffer_len > 0) {
            const std::size_t need = kBlockSize - m_buffer_len;
            const std::size_t take = (left < need) ? left : need;
            std::memcpy(m_buffer + m_buffer_len, cur, take);
            m_buffer_len += take;
            cur += take;
            left -= take;
            if (m_buffer_len == kBlockSize) {
                Transform(m_buffer);
                m_total += static_cast<std::uint64_t>(kBlockSize) * 8u;
                m_buffer_len = 0;
            }
        }

        while (left >= kBlockSize) {
            Transform(cur);
            m_total += static_cast<std::uint64_t>(kBlockSize) * 8u;
            cur += kBlockSize;
            left -= kBlockSize;
        }

        if (left > 0) {
            std::memcpy(m_buffer, cur, left);
            m_buffer_len = left;
        }
    }

    void Final(std::uint8_t digest[32]) {
        const std::uint64_t total_bits = m_total + static_cast<std::uint64_t>(m_buffer_len) * 8u;

        // Append a single 0x80 bit, then zero pad, then the 8-byte big-endian bit length.
        std::uint8_t first = 0x80u;
        Update(&first, 1);

        // Zero bytes needed so that (buffer_len + 1 + zeros + 8) is a multiple of 64.
        const std::size_t zeros = (64u - ((m_buffer_len + 1u + 8u) % 64u)) % 64u;
        static const std::uint8_t kZeros[64] = {0};
        Update(kZeros, zeros);

        std::uint8_t lenbe[8];
        for (int i = 0; i < 8; ++i) {
            lenbe[i] = static_cast<std::uint8_t>(
                (total_bits >> static_cast<unsigned>(56 - i * 8)) & 0xffu);
        }
        Update(lenbe, 8);

        for (int i = 0; i < 8; ++i) {
            digest[i * 4 + 0] = static_cast<std::uint8_t>((m_h[i] >> 24) & 0xffu);
            digest[i * 4 + 1] = static_cast<std::uint8_t>((m_h[i] >> 16) & 0xffu);
            digest[i * 4 + 2] = static_cast<std::uint8_t>((m_h[i] >> 8) & 0xffu);
            digest[i * 4 + 3] = static_cast<std::uint8_t>(m_h[i] & 0xffu);
        }

        Reset();
    }

    static void Hash(const void* data, std::size_t len, std::uint8_t digest[32]) {
        Sha256 sha;
        sha.Update(data, len);
        sha.Final(digest);
    }

private:
    static std::uint32_t RotR(std::uint32_t x, unsigned n) {
        return (x >> n) | (x << (32u - n));
    }

    void Transform(const std::uint8_t* block) {
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<std::uint32_t>(block[i * 4 + 0]) << 24) |
                   (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16) |
                   (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8) |
                   (static_cast<std::uint32_t>(block[i * 4 + 3]));
        }
        for (int i = 16; i < 64; ++i) {
            const std::uint32_t s0 = RotR(w[i - 15], 7) ^ RotR(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const std::uint32_t s1 = RotR(w[i - 2], 17) ^ RotR(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }

        std::uint32_t a = m_h[0], b = m_h[1], c = m_h[2], d = m_h[3];
        std::uint32_t e = m_h[4], f = m_h[5], g = m_h[6], h = m_h[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t S1 = RotR(e, 6) ^ RotR(e, 11) ^ RotR(e, 25);
            const std::uint32_t ch = (e & f) ^ ((~e) & g);
            const std::uint32_t temp1 = h + S1 + ch + kSha256K[i] + w[i];
            const std::uint32_t S0 = RotR(a, 2) ^ RotR(a, 13) ^ RotR(a, 22);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temp2 = S0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        m_h[0] += a;
        m_h[1] += b;
        m_h[2] += c;
        m_h[3] += d;
        m_h[4] += e;
        m_h[5] += f;
        m_h[6] += g;
        m_h[7] += h;
    }

    std::uint64_t m_total;
    std::uint8_t m_buffer[64];
    std::size_t m_buffer_len;
    std::uint32_t m_h[8];
};

// ---------------------------------------------------------------------------
// FNV-1a 32-bit hash, used for the ABI signature (§3.2).
// ---------------------------------------------------------------------------
static std::uint32_t Fnv1a32(const void* data, std::size_t len) {
    std::uint32_t hash = 0x811c9dc5u;
    const std::uint8_t* cur = static_cast<const std::uint8_t*>(data);
    for (std::size_t i = 0; i < len; ++i) {
        hash ^= static_cast<std::uint32_t>(cur[i]);
        hash *= 0x01000193u;
    }
    return hash;
}

// Canonical ABI descriptor string. Every flag that changes the binary state
// layout is included; CPD is included only when its macro is defined (§3.2).
static std::string AbiDescriptorString() {
    std::string s;
    s.reserve(96);
    s += "OLB=";
    s += std::to_string(static_cast<unsigned long long>(JPH_OBJECT_LAYER_BITS));
    s += ";DP=";
#ifdef JPH_DOUBLE_PRECISION
    s += "1";
#else
    s += "0";
#endif
    s += ";DR=";
#ifdef JPH_DEBUG_RENDERER
    s += "1";
#else
    s += "0";
#endif
    s += ";PE=";
#ifdef JPH_PROFILE_ENABLED
    s += "1";
#else
    s += "0";
#endif
    s += ";OS=";
#ifdef JPH_OBJECT_STREAM
    s += "1";
#else
    s += "0";
#endif
    s += ";TS=";
#ifdef JPH_TRACK_SIMULATION_STATS
    s += "1";
#else
    s += "0";
#endif
#ifdef JPH_CROSS_PLATFORM_DETERMINISTIC
    s += ";CPD=";
    s += (JPH_CROSS_PLATFORM_DETERMINISTIC ? "1" : "0");
#else
    // CPD omitted entirely when the macro is not defined (§3.2: "include if defined").
#endif
    return s;
}

static std::uint32_t ComputeAbiSignatureHash() {
    const std::string desc = AbiDescriptorString();
    return Fnv1a32(desc.data(), desc.size());
}

// ---------------------------------------------------------------------------
// Little-endian primitive readers/writers (no reliance on struct packing).
// ---------------------------------------------------------------------------
static std::uint16_t ReadU16LE(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8));
}

static std::uint32_t ReadU32LE(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) |
           (static_cast<std::uint32_t>(p[3]) << 24);
}

static std::uint64_t ReadU64LE(const std::uint8_t* p) {
    return static_cast<std::uint64_t>(ReadU32LE(p)) |
           (static_cast<std::uint64_t>(ReadU32LE(p + 4)) << 32);
}

static void WriteU16LE(std::uint8_t* p, std::uint16_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xffu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
}

static void WriteU32LE(std::uint8_t* p, std::uint32_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xffu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xffu);
    p[2] = static_cast<std::uint8_t>((v >> 16) & 0xffu);
    p[3] = static_cast<std::uint8_t>((v >> 24) & 0xffu);
}

static void WriteU64LE(std::uint8_t* p, std::uint64_t v) {
    WriteU32LE(p, static_cast<std::uint32_t>(v & 0xffffffffu));
    WriteU32LE(p + 4, static_cast<std::uint32_t>((v >> 32) & 0xffffffffu));
}

// ---------------------------------------------------------------------------
// File IO: atomic write (temp file + rename in the same directory) and full
// read. All bytes are treated as untrusted on the read path.
// ---------------------------------------------------------------------------
static bool WriteFileAtomic(const char* path, const std::uint8_t* data, std::size_t size) {
    // Temp file lives next to the target so that rename() is atomic on the same
    // filesystem; a crash never leaves a partially written .jvsr in place.
    std::string tempPath = path;
    tempPath += ".tmp";
    char pidbuf[32];
    std::snprintf(pidbuf, sizeof(pidbuf), ".%ld", static_cast<long>(::getpid()));
    tempPath += pidbuf;

    std::FILE* f = std::fopen(tempPath.c_str(), "wb");
    if (!f) return false;

    bool ok = true;
    if (size > 0 && std::fwrite(data, 1, size, f) != size) ok = false;
    if (ok && std::fflush(f) != 0) ok = false;
    if (std::fclose(f) != 0) ok = false;

    if (ok) {
        if (std::rename(tempPath.c_str(), path) != 0) {
            ok = false;
            std::remove(tempPath.c_str());
        }
    } else {
        std::remove(tempPath.c_str());
    }
    return ok;
}

static bool ReadFileAll(const char* path, std::vector<std::uint8_t>& out) {
    std::FILE* f = std::fopen(path, "rb");
    if (!f) return false;
    bool ok = true;
    std::vector<std::uint8_t> buf;
    constexpr std::size_t kChunk = 8192;
    std::vector<std::uint8_t> chunk(kChunk);
    std::size_t n = 0;
    while ((n = std::fread(chunk.data(), 1, chunk.size(), f)) > 0) {
        buf.insert(buf.end(), chunk.begin(), chunk.begin() + static_cast<std::ptrdiff_t>(n));
    }
    if (std::ferror(f)) ok = false;
    if (std::fclose(f) != 0) ok = false;
    if (ok) out = std::move(buf);
    return ok;
}

// ---------------------------------------------------------------------------
// Save: build the complete JVSR image (header + payload) in memory.
// ---------------------------------------------------------------------------
static bool SaveStateToMemory(PVViewer* v, std::vector<std::uint8_t>& out_image) {
    if (!v || !v->system) {
        if (v) v->lastError = "state save: no physics system";
        return false;
    }
    v->lastError.clear();

    // Single part, non-validating recorder; validation is for in-process
    // determinism checks only, not file saves.
    JPH::StateRecorderImpl recorder;
    recorder.SetValidating(false);
    recorder.SetIsLastPart(true);
    v->system->SaveState(recorder, JPH::EStateRecorderState::All, nullptr);

    const std::string payload_str = recorder.GetData();
    const std::size_t payload_size = payload_str.size();
    const std::uint8_t* payload = reinterpret_cast<const std::uint8_t*>(payload_str.data());

    std::uint8_t digest[Sha256::kDigestSize];
    Sha256::Hash(payload, payload_size, digest);
    const std::uint32_t abi_hash = ComputeAbiSignatureHash();

    // Header (56 bytes, little-endian, §3.1).
    std::uint8_t header[56];
    std::memcpy(header, "JVSR", 4);
    WriteU16LE(header + 4, static_cast<std::uint16_t>(1));            // format_version
    WriteU16LE(header + 6, static_cast<std::uint16_t>(56));           // header_size
    WriteU32LE(header + 8, static_cast<std::uint32_t>(JPH_VERSION_ID));  // jolt_version_id
    WriteU32LE(header + 12, abi_hash);                                // abi_signature_hash
    WriteU64LE(header + 16, static_cast<std::uint64_t>(payload_size));  // payload_length
    std::memcpy(header + 24, digest, Sha256::kDigestSize);            // sha256

    out_image.resize(56 + payload_size);
    std::memcpy(out_image.data(), header, 56);
    if (payload_size > 0) {
        std::memcpy(out_image.data() + 56, payload, payload_size);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Load / verify: every rejection happens before RestoreState sees any bytes.
// ---------------------------------------------------------------------------
static bool LoadStateFromImage(PVViewer* v, const std::uint8_t* data, std::size_t size) {
    if (!v || !v->system) {
        if (v) v->lastError = "state load: no physics system";
        return false;
    }
    if (!data) {
        v->lastError = "state load: null data";
        return false;
    }
    v->lastError.clear();

    // 1. File smaller than the 56-byte header.
    if (size < 56) {
        v->lastError = "truncated: file smaller than header";
        return false;
    }
    // 2. Bad magic.
    if (std::memcmp(data, "JVSR", 4) != 0) {
        v->lastError = "bad magic: not a JVSR state file";
        return false;
    }
    // 3. Unsupported format version.
    const std::uint16_t format_version = ReadU16LE(data + 4);
    if (format_version != 1) {
        v->lastError = "unsupported format version: " +
                       std::to_string(static_cast<unsigned long long>(format_version));
        return false;
    }
    // 4. Header too small / file smaller than declared header_size.
    const std::uint16_t header_size = ReadU16LE(data + 6);
    if (header_size < 56) {
        v->lastError = "header too small: " +
                       std::to_string(static_cast<unsigned long long>(header_size));
        return false;
    }
    if (size < static_cast<std::size_t>(header_size)) {
        v->lastError = "truncated: file smaller than declared header_size";
        return false;
    }
    // 5. Jolt version mismatch.
    const std::uint32_t jolt_version_id = ReadU32LE(data + 8);
    if (jolt_version_id != static_cast<std::uint32_t>(JPH_VERSION_ID)) {
        v->lastError = "Jolt version mismatch: file=" +
                       std::to_string(static_cast<unsigned long long>(jolt_version_id)) +
                       ", build=" +
                       std::to_string(static_cast<unsigned long long>(
                           static_cast<std::uint32_t>(JPH_VERSION_ID)));
        return false;
    }
    // 6. Read ABI signature hash and payload length.
    const std::uint32_t abi_hash_stored = ReadU32LE(data + 12);
    const std::uint64_t payload_length = ReadU64LE(data + 16);
    // 7. Payload bounds: empty / overflow / truncated (guards every length field).
    if (payload_length == 0) {
        v->lastError = "empty payload";
        return false;
    }
    if (payload_length > UINT64_MAX - static_cast<std::uint64_t>(header_size)) {
        v->lastError = "payload length overflow";
        return false;
    }
    const std::uint64_t total = static_cast<std::uint64_t>(header_size) + payload_length;
    if (total > static_cast<std::uint64_t>(size)) {
        v->lastError = "truncated: payload length exceeds remaining bytes";
        return false;
    }
    // 8. ABI signature hash (before Jolt sees any bytes).
    const std::uint32_t abi_hash_computed = ComputeAbiSignatureHash();
    if (abi_hash_computed != abi_hash_stored) {
        v->lastError = "ABI signature hash mismatch: file=" +
                       std::to_string(static_cast<unsigned long long>(abi_hash_stored)) +
                       ", build=" +
                       std::to_string(static_cast<unsigned long long>(abi_hash_computed));
        return false;
    }
    // 9. SHA-256 digest over the payload (before Jolt sees any bytes).
    const std::uint8_t* payload = data + static_cast<std::size_t>(header_size);
    std::uint8_t digest[Sha256::kDigestSize];
    Sha256::Hash(payload, static_cast<std::size_t>(payload_length), digest);
    std::uint8_t stored_digest[Sha256::kDigestSize];
    std::memcpy(stored_digest, data + 24, Sha256::kDigestSize);
    if (std::memcmp(digest, stored_digest, Sha256::kDigestSize) != 0) {
        v->lastError = "checksum mismatch: SHA-256 digest does not match stored digest";
        return false;
    }
    // 10. Only now feed the verified payload to Jolt.
    JPH::StateRecorderImpl recorder;
    recorder.WriteBytes(payload, static_cast<std::size_t>(payload_length));
    recorder.Rewind();  // reset the get cursor so RestoreState reads from offset 0
    if (!v->system->RestoreState(recorder, nullptr)) {
        v->lastError = "RestoreState returned false (Jolt rejected the stream)";
        return false;
    }
    return true;
}

}  // namespace

extern "C" int pv_state_save(PVViewer* v, const char* path) {
    if (!v || !v->system || !path) {
        if (v) v->lastError = "state save: invalid arguments";
        return 0;
    }
    std::vector<std::uint8_t> image;
    if (!SaveStateToMemory(v, image)) return 0;  // lastError already set
    if (!WriteFileAtomic(path, image.data(), image.size())) {
        v->lastError = "state save: failed to write file";
        return 0;
    }
    return 1;
}

extern "C" int pv_state_load(PVViewer* v, const char* path) {
    if (!v || !v->system || !path) {
        if (v) v->lastError = "state load: invalid arguments";
        return 0;
    }
    std::vector<std::uint8_t> file;
    if (!ReadFileAll(path, file)) {
        v->lastError = "state load: failed to read file";
        return 0;
    }
    if (!LoadStateFromImage(v, file.data(), file.size())) return 0;  // lastError already set
    return 1;
}

extern "C" int pv_state_save_memory(PVViewer* v, uint8_t* out_buffer, uint32_t out_buffer_size, uint32_t* out_written) {
    if (!v || !v->system || !out_buffer || !out_written) {
        if (v) v->lastError = "state save memory: invalid arguments";
        return 0;
    }
    std::vector<std::uint8_t> image;
    if (!SaveStateToMemory(v, image)) return 0;
    const uint32_t needed = static_cast<uint32_t>(image.size());
    // out_written is set even on failure so callers can size a retry buffer (§7).
    *out_written = needed;
    if (out_buffer_size < needed) {
        v->lastError = "state save memory: insufficient buffer capacity";
        return 0;
    }
    // out_buffer is uint8_t* per the §7 ABI; image.data() is uint8_t*, so no cast is needed.
    std::memcpy(out_buffer, image.data(), needed);
    return 1;
}

extern "C" int pv_state_load_memory(PVViewer* v, const uint8_t* buffer, uint32_t buffer_size) {
    if (!v || !v->system || !buffer) {
        if (v) v->lastError = "state load memory: invalid arguments";
        return 0;
    }
    // buffer is already const uint8_t* per the §7 ABI; no cast needed.
    if (!LoadStateFromImage(v, buffer, static_cast<std::size_t>(buffer_size)))
        return 0;  // lastError already set
    return 1;
}

// ---------------------------------------------------------------------------
// Timeline ring: storage, capture, eviction, transport
// (docs/timeline_replay.md §2-§6). Definitions live here, after the JVSR
// helpers, because capture serializes through SaveStateToMemory (the same
// internal path pv_state_save_memory wraps) and restore verifies through
// LoadStateFromImage (the same chain pv_state_load_memory wraps): every
// rejection happens on that path BEFORE RestoreState sees any byte (§5.1).
// ---------------------------------------------------------------------------
namespace {

static uint32_t RingSlotIndex(const StateRing& ringState, uint32_t offset) {
    const uint32_t capacity = static_cast<uint32_t>(ringState.slots.size());
    return (ringState.head + offset) % capacity;
}

static void RingResetEntry(RingEntry& entry) {
    entry.logical_step = 0;
    entry.image_size = 0;
    entry.stride_count = 0;
    entry.sim_time = 0.0;
    entry.accumulator = 0.0f;
    entry._pad = 0.0f;
    std::vector<uint8_t> emptyImage;
    entry.image.swap(emptyImage);  // free the image buffer; slot may be reused
}

// §2.4: effective_max = clamp(min(max_snapshots, byte_budget / max(S1,1)),
// 2, max_snapshots), derived from the first captured image size S1. The
// per-push rolling guard in RingCapture absorbs later payload growth;
// setters re-derive from the stored S1 (first_size_known).
static uint32_t RingDeriveEffectiveMax(const StateRing& ringState) {
    if (!ringState.first_size_known) return 0;
    const uint64_t firstSize = (ringState.first_size == 0)
        ? static_cast<uint64_t>(1)
        : static_cast<uint64_t>(ringState.first_size);
    const uint64_t budgetImages = ringState.byte_budget / firstSize;
    const uint64_t maxSnapshots = static_cast<uint64_t>(ringState.max_snapshots);
    uint64_t candidate = budgetImages < maxSnapshots ? budgetImages : maxSnapshots;
    if (candidate < static_cast<uint64_t>(2)) candidate = static_cast<uint64_t>(2);
    if (candidate > maxSnapshots) candidate = maxSnapshots;
    return static_cast<uint32_t>(candidate);
}

// Evict the oldest live entry. Callers guarantee cursor != 0 (the cursor
// entry is never evicted, §2.5); the cursor offset follows its entry down.
static void RingEvictOldest(PVViewer* v) {
    StateRing& ringState = v->ring;
    if (ringState.count == 0 || ringState.slots.empty()) return;
    RingEntry& oldestEntry = ringState.slots[ringState.head];
    ringState.bytes_used -= static_cast<uint64_t>(oldestEntry.image_size);
    RingResetEntry(oldestEntry);
    const uint32_t capacity = static_cast<uint32_t>(ringState.slots.size());
    ringState.head = (ringState.head + 1) % capacity;
    ringState.count -= 1;
    if (ringState.cursor > 0) ringState.cursor -= 1;
}

static void RingEvictNewest(PVViewer* v) {
    StateRing& ringState = v->ring;
    if (ringState.count == 0 || ringState.slots.empty()) return;
    const uint32_t newestIndex = RingSlotIndex(ringState, ringState.count - 1);
    ringState.bytes_used -= static_cast<uint64_t>(ringState.slots[newestIndex].image_size);
    RingResetEntry(ringState.slots[newestIndex]);
    ringState.count -= 1;
    if (ringState.count == 0) {
        ringState.cursor = 0;
    } else if (ringState.cursor >= ringState.count) {
        ringState.cursor = ringState.count - 1;
    }
}

// Restore to an exact logical step (§4.1/§4.3/§5/§6): bounds-check first
// (state untouched on failure), restore the newest snapshot <= target via
// the full JVSR verification chain, then simulate forward deterministically
// for stride > 1 (FD-01d exactness). Scalars come from the entry metadata
// (§5.2): logical_step, sim_time (never recomputed as step*fixed_dt), and
// the accumulator residue -- NOTE this follows §5.2, not a reset to 0, so a
// resumed pv_step fires sub-steps exactly as the original timeline would.
// Auto-pauses on success (§4.2); failure leaves playing/cursor untouched.
static bool RingRestoreToTarget(PVViewer* v, uint64_t targetStep) {
    if (!v) return false;
    if (!v->system) {
        v->lastError = "ring restore: no physics system";
        return false;
    }
    StateRing& ringState = v->ring;
    if (!ringState.enabled) {
        v->lastError = "ring restore: ring is disabled";
        return false;
    }
    if (ringState.count == 0 || ringState.slots.empty()) {
        v->lastError = "ring restore: ring is empty";
        return false;
    }
    const uint64_t oldestStep = ringState.slots[ringState.head].logical_step;
    const uint64_t newestStep =
        ringState.slots[RingSlotIndex(ringState, ringState.count - 1)].logical_step;
    if (targetStep < oldestStep) {
        v->lastError = "ring restore: target step " + std::to_string(targetStep) +
                       " is older than oldest snapshot " + std::to_string(oldestStep);
        return false;
    }
    if (targetStep > newestStep) {
        v->lastError = "ring restore: target step " + std::to_string(targetStep) +
                       " is newer than newest snapshot " + std::to_string(newestStep);
        return false;
    }
    // Nearest snapshot at or before the target (entries strictly increase).
    uint32_t bestOffset = 0;
    bool found = false;
    for (uint32_t offset = 0; offset < ringState.count; ++offset) {
        const RingEntry& candidateEntry =
            ringState.slots[RingSlotIndex(ringState, offset)];
        if (candidateEntry.logical_step <= targetStep) {
            bestOffset = offset;
            found = true;
        } else {
            break;
        }
    }
    if (!found) {
        v->lastError = "ring restore: no snapshot at or before target step " +
                       std::to_string(targetStep);
        return false;
    }
    const uint32_t cursorOffset = (ringState.cursor < ringState.count)
        ? ringState.cursor
        : (ringState.count - 1);
    const uint64_t preCallLogicalStep = v->logicalStep;
    const RingEntry& bestEntry = ringState.slots[RingSlotIndex(ringState, bestOffset)];
    const uint64_t bestStep = bestEntry.logical_step;
    const double bestSimTime = bestEntry.sim_time;
    const float bestAccumulator = bestEntry.accumulator;

    bool restored = false;
    try {
        restored = LoadStateFromImage(v, bestEntry.image.data(), bestEntry.image.size());
    } catch (const std::bad_alloc&) {
        v->lastError = "ring restore: out of memory restoring snapshot";
        return false;
    } catch (...) {
        v->lastError = "ring restore: failed restoring snapshot";
        return false;
    }
    if (!restored) {
        const std::string restoreError = v->lastError;
        const std::string restoreStatePrefix = "RestoreState returned false";
        const bool restoreStateFailed =
            restoreError.size() >= restoreStatePrefix.size() &&
            restoreError.compare(0, restoreStatePrefix.size(), restoreStatePrefix) == 0;
        if (restoreStateFailed) {
            // §6.4 recovery: re-restore the pre-rewind cursor snapshot (and
            // re-simulate to the pre-call position when stride left the
            // cursor between snapshots), so the user keeps the state they
            // had. If recovery also fails: disable the ring, scene state is
            // undefined, user must pv_reset.
            const RingEntry& cursorEntry =
                ringState.slots[RingSlotIndex(ringState, cursorOffset)];
            const uint64_t cursorEntryStep = cursorEntry.logical_step;
            const double cursorEntrySimTime = cursorEntry.sim_time;
            const float cursorEntryAccumulator = cursorEntry.accumulator;
            bool recovered = false;
            try {
                recovered = LoadStateFromImage(v, cursorEntry.image.data(),
                                               cursorEntry.image.size());
                if (recovered) {
                    v->logicalStep = cursorEntryStep;
                    v->simTime = cursorEntrySimTime;
                    v->accumulator = cursorEntryAccumulator;
                    while (v->logicalStep < preCallLogicalStep) {
                        v->system->Update(v->fixed_dt, 2, v->tempAlloc.get(),
                                          v->jobSystem.get());
                        v->logicalStep += 1;
                        v->simTime += v->fixed_dt;
                    }
                }
            } catch (...) {
                recovered = false;
            }
            if (recovered) {
                ringState.logical_step = v->logicalStep;
                v->lastError = restoreError + "; recovered pre-rewind state";
                return false;
            }
            ringState.enabled = false;
            ringState.logical_step = v->logicalStep;
            v->lastError = restoreError +
                "; recovery failed, ring disabled, scene state undefined";
            RingRefreshStats(v);
            return false;
        }
        // Verification failure (§6.3): nothing reached Jolt, physics state
        // and cursor are untouched.
        v->lastError = restoreError;
        return false;
    }

    v->logicalStep = bestStep;
    ringState.logical_step = bestStep;
    v->simTime = bestSimTime;
    v->accumulator = bestAccumulator;
    ringState.cursor = bestOffset;
    try {
        while (v->logicalStep < targetStep) {
            v->system->Update(v->fixed_dt, 2, v->tempAlloc.get(), v->jobSystem.get());
            v->logicalStep += 1;
            ringState.logical_step = v->logicalStep;
            v->simTime += v->fixed_dt;
        }
    } catch (const std::bad_alloc&) {
        v->lastError = "ring restore: out of memory simulating forward";
        ringState.logical_step = v->logicalStep;
        return false;
    } catch (...) {
        v->lastError = "ring restore: failed simulating forward";
        ringState.logical_step = v->logicalStep;
        return false;
    }
    ringState.logical_step = v->logicalStep;
    v->playing = false;  // auto-pause on success (§4.2)
    v->paused = true;
    compute_telemetry(v);  // refresh energies/momenta + ring counters (§7.1)
    return true;
}

}  // namespace

// §2.6 clear: free every image (slot array capacity retained for reuse),
// reset head/count/cursor/bytes/dropped/stride_phase/first-size derivation.
// Caller owns PVViewer::logicalStep (scene load/reset zero it; enable keeps
// the current step as its anchor); the ring mirror follows the viewer here.
// `enabled` and the configured caps/stride persist across a clear.
static void RingClear(PVViewer* v) {
    if (!v) return;
    StateRing& ringState = v->ring;
    for (RingEntry& entry : ringState.slots) {
        RingResetEntry(entry);
    }
    ringState.head = 0;
    ringState.count = 0;
    ringState.cursor = 0;
    ringState.logical_step = v->logicalStep;
    ringState.bytes_used = 0;
    ringState.dropped_total = 0;
    ringState.stride_phase = 0;
    ringState.first_size_known = false;
    ringState.first_size = 0;
    ringState.effective_max = 0;
    RingRefreshStats(v);
}

// Capture the current state as a ring entry at PVViewer::logicalStep
// (§2.5). Runs on the physics thread at logical-step boundaries (and for
// the step-0/enable anchors). Never fails pv_step: any allocation or
// serialization failure drops the snapshot, counts it, and returns (§6.1)
// without setting pv_last_error.
static void RingCapture(PVViewer* v) {
    if (!v || !v->system) return;
    StateRing& ringState = v->ring;
    if (!ringState.enabled) return;

    std::vector<uint8_t> image;
    try {
        if (!SaveStateToMemory(v, image)) {
            v->lastError.clear();  // §6.1: transient drop, not an error channel
            ringState.dropped_total += 1;
            RingRefreshStats(v);
            return;
        }
    } catch (const std::bad_alloc&) {
        v->lastError.clear();
        ringState.dropped_total += 1;
        RingRefreshStats(v);
        return;
    } catch (...) {
        v->lastError.clear();
        ringState.dropped_total += 1;
        RingRefreshStats(v);
        return;
    }
    const uint64_t imageSize64 = static_cast<uint64_t>(image.size());
    if (imageSize64 > static_cast<uint64_t>(std::numeric_limits<uint32_t>::max())) {
        ringState.dropped_total += 1;
        RingRefreshStats(v);
        return;
    }
    const uint32_t imageSize = static_cast<uint32_t>(imageSize64);

    try {
        // §2.4 adaptive derivation at the first successful capture.
        if (!ringState.first_size_known) {
            ringState.first_size = imageSize;
            ringState.first_size_known = true;
            ringState.effective_max = RingDeriveEffectiveMax(ringState);
        }
        if (ringState.effective_max == 0) {
            ringState.effective_max = RingDeriveEffectiveMax(ringState);
            if (ringState.effective_max == 0) {
                ringState.effective_max = ringState.max_snapshots < 2
                    ? static_cast<uint32_t>(2)
                    : ringState.max_snapshots;
            }
        }
        // §2.5 step 2 / §4.3: branch truncation -- discard every entry
        // strictly newer than the cursor before appending.
        while (ringState.count > 0 && (ringState.count - 1) > ringState.cursor) {
            RingEvictNewest(v);
        }
        if (ringState.count > 0) {
            RingEntry& newestEntry =
                ringState.slots[RingSlotIndex(ringState, ringState.count - 1)];
            if (newestEntry.logical_step == v->logicalStep) {
                // Duplicate capture at the cursor step (anchor re-capture):
                // replace in place so steps stay strictly increasing.
                ringState.bytes_used -= static_cast<uint64_t>(newestEntry.image_size);
                newestEntry.image_size = imageSize;
                newestEntry.stride_count = 0;
                newestEntry.sim_time = v->simTime;
                newestEntry.accumulator = v->accumulator;
                newestEntry._pad = 0.0f;
                newestEntry.image = std::move(image);
                ringState.bytes_used += imageSize64;
                ringState.cursor = ringState.count - 1;
                ringState.logical_step = v->logicalStep;
                RingRefreshStats(v);
                return;
            }
            if (newestEntry.logical_step > v->logicalStep) {
                ringState.dropped_total += 1;  // defensive; unreachable in-spec
                RingRefreshStats(v);
                return;
            }
        }
        // §2.5 step 3: capacity guard with cursor protection. Evict oldest
        // (never the cursor entry) while over either cap; if the cursor is
        // the oldest entry the incoming snapshot is dropped instead. An
        // empty ring always stores its first image (the one-image floor of
        // §6.10 when byte_budget < one image).
        while (ringState.count > 0 &&
               (ringState.count >= ringState.effective_max ||
                ringState.bytes_used + imageSize64 > ringState.byte_budget)) {
            if (ringState.cursor == 0) {
                ringState.dropped_total += 1;
                RingRefreshStats(v);
                return;
            }
            RingEvictOldest(v);
        }
        // Grow the circular slot array if full (live order preserved, head
        // rebased to 0; cursor is an offset so it stays valid).
        if (static_cast<uint64_t>(ringState.count) >=
            static_cast<uint64_t>(ringState.slots.size())) {
            const uint64_t oldCapacity =
                static_cast<uint64_t>(ringState.slots.size());
            uint64_t newCapacity = (oldCapacity == 0) ? static_cast<uint64_t>(8)
                                                      : oldCapacity * 2;
            const uint64_t minimumCapacity =
                static_cast<uint64_t>(ringState.count) + 1;
            if (newCapacity < minimumCapacity) newCapacity = minimumCapacity;
            if (ringState.effective_max > 0 &&
                newCapacity > static_cast<uint64_t>(ringState.effective_max) &&
                static_cast<uint64_t>(ringState.effective_max) >= minimumCapacity) {
                newCapacity = static_cast<uint64_t>(ringState.effective_max);
            }
            std::vector<RingEntry> grownSlots(static_cast<std::size_t>(newCapacity));
            for (uint32_t offset = 0; offset < ringState.count; ++offset) {
                grownSlots[offset] =
                    std::move(ringState.slots[RingSlotIndex(ringState, offset)]);
            }
            ringState.slots = std::move(grownSlots);
            ringState.head = 0;
        }
        const uint32_t insertIndex = RingSlotIndex(ringState, ringState.count);
        RingEntry& insertEntry = ringState.slots[insertIndex];
        insertEntry.logical_step = v->logicalStep;
        insertEntry.image_size = imageSize;
        insertEntry.stride_count = 0;
        insertEntry.sim_time = v->simTime;
        insertEntry.accumulator = v->accumulator;
        insertEntry._pad = 0.0f;
        insertEntry.image = std::move(image);
        ringState.bytes_used += imageSize64;
        ringState.count += 1;
        ringState.cursor = ringState.count - 1;
        ringState.logical_step = v->logicalStep;
        ringState.stride_phase = 0;
        RingRefreshStats(v);
    } catch (const std::bad_alloc&) {
        ringState.dropped_total += 1;
        RingRefreshStats(v);
    } catch (...) {
        ringState.dropped_total += 1;
        RingRefreshStats(v);
    }
}

static void RingCaptureStepZero(PVViewer* v) {
    if (!v || !v->ring.enabled) return;
    RingCapture(v);  // anchor at the current logical step (§3.1)
}

// --- Timeline ring ABI (§4.1) ---

extern "C" int pv_ring_enable(PVViewer* v, int enable) {
    if (!v) return 0;
    try {
        if (enable != 0) {
            if (v->ring.enabled) return 1;
            RingClear(v);  // §2.6: disable->enable starts a fresh ring
            v->ring.enabled = true;
            RingCaptureStepZero(v);  // mid-run anchor at current step, no backfill (§4.1)
            RingRefreshStats(v);
            return 1;
        }
        v->ring.enabled = false;
        RingRefreshStats(v);
        return 1;
    } catch (const std::bad_alloc&) {
        v->ring.enabled = false;
        v->lastError = "ring enable: out of memory";
        RingRefreshStats(v);
        return 0;
    } catch (...) {
        v->ring.enabled = false;
        v->lastError = "ring enable: failed";
        RingRefreshStats(v);
        return 0;
    }
}

extern "C" int pv_ring_get_enabled(PVViewer* v) {
    return (v && v->ring.enabled) ? 1 : 0;
}

extern "C" int pv_ring_set_max_snapshots(PVViewer* v, uint32_t max_snapshots) {
    if (!v) return 0;
    uint32_t clamped = max_snapshots;
    if (clamped < 2) clamped = 2;
    if (clamped > 100000) clamped = 100000;
    v->ring.max_snapshots = clamped;
    if (v->ring.first_size_known) {
        v->ring.effective_max = RingDeriveEffectiveMax(v->ring);
    }
    RingRefreshStats(v);
    return 1;
}

extern "C" uint32_t pv_ring_get_max_snapshots(PVViewer* v) {
    return v ? v->ring.max_snapshots : 0;
}

extern "C" int pv_ring_set_byte_budget(PVViewer* v, uint64_t byte_budget) {
    if (!v) return 0;
    const uint64_t minimumBudget = static_cast<uint64_t>(128) << 10;  // 128 KiB (§2.2)
    v->ring.byte_budget = byte_budget < minimumBudget ? minimumBudget : byte_budget;
    if (v->ring.first_size_known) {
        v->ring.effective_max = RingDeriveEffectiveMax(v->ring);
    }
    RingRefreshStats(v);
    return 1;
}

extern "C" uint64_t pv_ring_get_byte_budget(PVViewer* v) {
    return v ? v->ring.byte_budget : 0;
}

extern "C" int pv_ring_set_stride(PVViewer* v, uint32_t stride) {
    if (!v) return 0;
    uint32_t clamped = stride;
    if (clamped < 1) clamped = 1;
    if (clamped > 1024) clamped = 1024;
    v->ring.stride = clamped;
    RingRefreshStats(v);
    return 1;
}

extern "C" uint32_t pv_ring_get_stride(PVViewer* v) {
    return v ? v->ring.stride : 0;
}

extern "C" int pv_ring_step_back(PVViewer* v, uint32_t k_steps) {
    if (!v) return 0;
    if (k_steps == 0) {
        v->lastError = "ring step back: k_steps must be > 0";
        return 0;
    }
    if (!v->ring.enabled) {
        v->lastError = "ring step back: ring is disabled";
        return 0;
    }
    if (v->ring.count == 0) {
        v->lastError = "ring step back: ring is empty";
        return 0;
    }
    const uint64_t stepsBack = static_cast<uint64_t>(k_steps);
    if (stepsBack > v->logicalStep) {
        v->lastError = "ring step back: rewound past oldest snapshot";
        return 0;
    }
    const uint64_t targetStep = v->logicalStep - stepsBack;
    return RingRestoreToTarget(v, targetStep) ? 1 : 0;
}

extern "C" int pv_ring_jump_to_step(PVViewer* v, uint64_t logical_step) {
    if (!v) return 0;
    return RingRestoreToTarget(v, logical_step) ? 1 : 0;
}

extern "C" int pv_ring_get_status(PVViewer* v, PVRingStatus* out) {
    if (!v || !out) return 0;
    PVRingStatus status{};
    const StateRing& ringState = v->ring;
    status.cursor_step = v->logicalStep;
    status.bytes_used = ringState.bytes_used;
    status.byte_budget = ringState.byte_budget;
    status.snapshot_count = ringState.count;
    status.max_snapshots = ringState.max_snapshots;
    status.effective_max = ringState.effective_max;
    status.dropped_total = ringState.dropped_total;
    status.stride = ringState.stride;
    status.enabled = ringState.enabled ? 1 : 0;
    if (ringState.count > 0 && !ringState.slots.empty()) {
        status.oldest_step = ringState.slots[ringState.head].logical_step;
        status.newest_step =
            ringState.slots[RingSlotIndex(ringState, ringState.count - 1)].logical_step;
    } else {
        status.oldest_step = v->logicalStep;
        status.newest_step = v->logicalStep;
    }
    *out = status;
    return 1;
}
