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
} PVStats;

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

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* PV_PHYSICS_VIEWER_H */