#ifndef PV_PHYSICS_VIEWER_H
#define PV_PHYSICS_VIEWER_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque handle to the viewer instance. */
typedef struct PVViewer PVViewer;

/* Math POD types (plain old data, layout-stable across the ABI boundary). */
typedef struct PVVec3 {
    float x;
    float y;
    float z;
} PVVec3;

typedef struct PVQuat {
    float x;
    float y;
    float z;
    float w;
} PVQuat;

typedef struct PVMat44 {
  float m[16];
} PVMat44;

/* Body handle / snapshot. */
typedef struct PVBodyHandle {
    uint32_t id;
    PVVec3 position;
    PVQuat rotation;
} PVBodyHandle;

typedef struct PVBodySnapshot {
    uint32_t id;
    PVVec3 position;
    PVQuat rotation;
} PVBodySnapshot;

/* Simulation / rendering statistics. */
typedef struct PVStats {
    float step_time_ms;
    float render_time_ms;
    float fps;
    uint32_t active_bodies;
    uint32_t sleeping_bodies;
    uint32_t broadphase_pairs;
    uint32_t narrowphase_contacts;
    float total_kinetic_energy;
    float total_potential_energy;
    float linear_momentum_x;
    float linear_momentum_y;
    float linear_momentum_z;
    float angular_momentum_x;
    float angular_momentum_y;
    float angular_momentum_z;
    uint32_t island_count;  /**< Upper-bound proxy for island count = non-static body count.
     * Static bodies excluded from active/sleeping counters.
     * island_count == active_bodies + sleeping_bodies after telemetry compute. */
    float avg_collision_step_ms;
    float solver_residual_drift;
    /* === Timeline ring counters (appended at END only; uint32_t keeps
     * alignof(PVStats) == 4; see docs/timeline_replay.md §7.1). Full detail
     * via pv_ring_get_status() / PVRingStatus below. === */
    uint32_t ring_snapshots;    /**< Live ring entries. */
    uint32_t ring_dropped;      /**< Cumulative dropped captures since enable/scene load. */
    uint32_t ring_effective_max;/**< Derived capacity (§2.4); 0 when disabled. */
    uint32_t ring_stride;       /**< Configured capture stride. */
} PVStats;

/* Timeline ring status POD (docs/timeline_replay.md §4.1): layout-stable,
 * 64 B / 8-aligned; u64 fields first so natural alignment holds. */
typedef struct PVRingStatus {
    uint64_t oldest_step;      /* logical step of oldest live snapshot (== cursor if 1 entry) */
    uint64_t newest_step;      /* logical step of newest live snapshot */
    uint64_t cursor_step;      /* current timeline position */
    uint64_t bytes_used;       /* rolling sum of live image bytes */
    uint64_t byte_budget;      /* configured byte cap */
    uint32_t snapshot_count;   /* live entries */
    uint32_t max_snapshots;    /* configured count cap */
    uint32_t effective_max;    /* derived capacity (§2.4); 0 before first capture */
    uint32_t dropped_total;    /* cumulative dropped captures since enable/scene load */
    uint32_t stride;           /* configured stride */
    uint32_t enabled;          /* 1 = enabled */
} PVRingStatus;

#ifdef __cplusplus
static_assert(sizeof(PVRingStatus) == 64 && alignof(PVRingStatus) == 8,
              "PVRingStatus layout must be 64 bytes / 8-aligned (timeline_replay.md §4.1)");
#endif

/* Debug draw show flags (bitmask). */
typedef enum PVShowFlags {
    SOLID = 1 << 0,
    WIREFRAME = 1 << 1,
    AABB = 1 << 2,
    CONTACTS = 1 << 3,
    NORMALS = 1 << 4,
    CONSTRAINTS = 1 << 5,
    COM = 1 << 6,
    VELOCITY = 1 << 7,
    SOFTBODY = 1 << 8,
    GRID = 1 << 9,
} PVShowFlags;

/* Viewer creation / destruction. */
PVViewer* pv_create(void);
void pv_destroy(PVViewer* viewer);

/* Time control / transport. */
void pv_set_playing(PVViewer* viewer, bool playing);
bool pv_get_playing(PVViewer* viewer);
void pv_set_single_step(PVViewer* viewer, bool single_step);
bool pv_get_single_step(PVViewer* viewer);
void pv_request_step(PVViewer* viewer);

/* Scene management. */
int pv_load_scene(PVViewer* viewer, const char* scene_name);
uint32_t pv_scene_count(void);
const char* pv_scene_name(uint32_t index);
void pv_reset(PVViewer* viewer);

/* Time control. */
void pv_set_time_scale(PVViewer* viewer, float scale);
float pv_get_time_scale(PVViewer* viewer);
void pv_step(PVViewer* viewer, float dt);
void pv_set_paused(PVViewer* viewer, int paused);
int pv_get_paused(PVViewer* viewer);

/* Body inspection. */
uint32_t pv_get_body_count(PVViewer* viewer);
uint32_t pv_get_body_snapshots(PVViewer* viewer, PVBodySnapshot* snapshots, uint32_t max_count);

/* === Slice 3: Body-state query ABI === */

/** Per-body state query POD — layout-stable, appended to the header.
 *  Field order matches the canonical §1.3 hash layout so that --hash-state
 *  can hash the struct bytes in order (id, position, rotation, linear_vel,
 *  angular_vel, active/sleeping).
 *  All SI units; float fields are IEEE-754 binary32 bit patterns.
 *  Sleeping = added && !IsActive (documented in pv_get_body_state). */
typedef struct PVBodyState {
    uint32_t            id;          /* Body ID */
    PVVec3              position;    /* COM position xyz (m) */
    PVQuat              rotation;    /* Rotation quaternion xyzw (dimensionless) */
    PVVec3              linear_velocity; /* Linear velocity xyz (m/s) */
    PVVec3              angular_velocity;  /* Angular velocity xyz (rad/s) */
    uint8_t             active;      /* 1 = awake/active, 0 = sleeping */
    uint8_t             pad[3];      /* keep struct 4-aligned; hash reads fields individually */
} PVBodyState;

#ifdef __cplusplus
static_assert(sizeof(PVBodyState) == 60 && alignof(PVBodyState) == 4,
              "PVBodyState layout must be 60 bytes / 4-aligned for JVSR §1.3 hash ABI");
#endif

/** Query per-body state, sorted ascending by BodyID index.
 *  Fills up to max_count entries. Returns number of entries written (0 on null
 *  viewer/out/max_count==0).
 *  Enumerates bodies via PhysicsSystem::GetBodies + BodyInterface getters.
 *  Sleeping flag is computed as: added && !IsActive.
 *  Caller must ensure out points to at least max_count * sizeof(PVBodyState) bytes. */
uint32_t pv_get_body_state(PVViewer* v, PVBodyState* out, uint32_t max_count);

/* Seeded reset: re-builds the scene physics with the given seed for the RNG/
 * initialization path, enabling deterministic reset comparison (FD-01a).
 * Stores seed in viewer; resets accumulator/simTime/telemetry; reloads the
 * current scene via the existing pv_load_scene path.  Jolt scenes currently
 * consume no RNG — the seed is recorded for future stochastic scene builders
 * (doc open question Q4).  Identical seed + identical call sequence reproduces
 * identical post-reset state. */
int pv_reset_with_seed(PVViewer* v, uint64_t seed);

/* Job-system worker thread count applied at viewer creation (JV_THREADS env
 * var, else max(1, hardware_concurrency()-1)); docs/headless_cli.md §1.6/§4.2.
 * Returns 0 on null viewer. Lets FD-01 sweep evidence confirm the pool size. */
int pv_get_worker_threads(PVViewer* v);

/* Statistics. */
void pv_get_stats(PVViewer* viewer, PVStats* stats);

/* Debug draw flags. */
void pv_set_show_flags(PVViewer* viewer, uint32_t flags);
uint32_t pv_get_show_flags(PVViewer* viewer);

/* Camera control. */
void pv_camera_orbit(PVViewer* viewer, float yaw, float pitch, float distance);
void pv_camera_fly(PVViewer* viewer, float forward, float right, float up);
void pv_camera_zoom(PVViewer* viewer, float delta);
void pv_camera_focus_body(PVViewer* viewer, uint32_t body_id);
void pv_camera_view_matrix(PVViewer* viewer, PVMat44* out);
void pv_camera_projection_matrix(PVViewer* viewer, PVMat44* out);

/* Interaction. */
int pv_raycast(PVViewer* viewer,
               float ox, float oy, float oz,
               float dx, float dy, float dz,
               uint32_t* out_body_id,
               float* out_hit_t,
               PVVec3* out_hit_pos,
               PVVec3* out_hit_normal);
void pv_apply_impulse(PVViewer* viewer, uint32_t body_id, float ix, float iy, float iz);

/* Graphics / headless. */
int pv_init_graphics(PVViewer* v, int headless, int width, int height);
void pv_shutdown_graphics(PVViewer* v);
int pv_render_frame(PVViewer* v);
int pv_dump_png(PVViewer* v, const char* path);
void pv_resize(PVViewer* v, int width, int height);
int pv_window_should_close(PVViewer* v);
void pv_window_poll_events(PVViewer* v);
const char* pv_last_error(PVViewer* v);

/* --- State save/load (file-based) ---
 * Returns 1 on success, 0 on failure. On failure pv_last_error() carries a
 * human-readable description of the rejection condition. The simulation should
 * be paused before calling pv_state_save / pv_state_load.
 */
int pv_state_save(PVViewer* viewer, const char* path);
int pv_state_load(PVViewer* viewer, const char* path);

/* --- State save/load (in-memory, for ring-buffer timeline replay) ---
 * out_buffer is caller-owned; out_size receives the number of bytes written
 * (the complete JVSR header + payload image, byte-identical to a .jvsr file).
 * Returns 1 on success, 0 on failure. All pointer arguments must be non-null.
 */
int pv_state_save_memory(PVViewer* viewer, uint8_t* out_buffer, uint32_t out_buffer_size, uint32_t* out_written);
int pv_state_load_memory(PVViewer* viewer, const uint8_t* buffer, uint32_t buffer_size);

/* --- Timeline ring buffer (docs/timeline_replay.md §2-§6) ---
 * In-memory JVSR ring: capture at logical-step boundaries inside pv_step,
 * rewind/jump via the full JVSR verification chain before RestoreState.
 * Return convention matches the state ABI: int 1 = success, 0 = failure
 * with pv_last_error set. Defaults: 600 snapshots, 64 MiB, stride 1,
 * disabled (zero capture cost). Setters clamp (see §4.1); transport
 * auto-pauses on success (§4.2).
 */
int      pv_ring_enable(PVViewer* v, int enable);          /* 1 ok; enable mid-run starts at current step (no backfill) */
int      pv_ring_get_enabled(PVViewer* v);                 /* non-zero = enabled */
int      pv_ring_set_max_snapshots(PVViewer* v, uint32_t max_snapshots); /* clamp [2,100000]; 1 ok */
uint32_t pv_ring_get_max_snapshots(PVViewer* v);
int      pv_ring_set_byte_budget(PVViewer* v, uint64_t byte_budget);    /* clamp >= 128 KiB; 1 ok */
uint64_t pv_ring_get_byte_budget(PVViewer* v);
int      pv_ring_set_stride(PVViewer* v, uint32_t stride); /* clamp [1,1024]; 1 ok */
uint32_t pv_ring_get_stride(PVViewer* v);

/* Rewind k_steps logical steps from the cursor. Auto-pauses on success.
 * 0 + pv_last_error if k_steps == 0, ring empty/disabled, or target < oldest_step. */
int      pv_ring_step_back(PVViewer* v, uint32_t k_steps);
/* Jump to an exact logical step: restore newest snapshot <= target, then
 * simulate forward deterministically to target (stride>1). Auto-pauses on success.
 * 0 if target > newest_step or target < oldest_step. */
int      pv_ring_jump_to_step(PVViewer* v, uint64_t logical_step);

/* Status query. */
int      pv_ring_get_status(PVViewer* v, PVRingStatus* out); /* 1 = filled; 0 on null args */

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* PV_PHYSICS_VIEWER_H */