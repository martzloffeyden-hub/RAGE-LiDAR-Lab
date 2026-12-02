#ifndef LIDAR_LAB_H
#define LIDAR_LAB_H

#include <stdint.h>

#if defined(_WIN32) && defined(LIDAR_LAB_BUILD)
#define LV_API __declspec(dllexport)
#elif defined(_WIN32)
#define LV_API __declspec(dllimport)
#else
#define LV_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct LvScene LvScene;

enum { LV_OK = 0, LV_BAD_ARGUMENT = -1, LV_CAPACITY = -2, LV_NO_MEMORY = -3 };
enum {
    LV_RESULT_BAD_RAY = 1u,
    LV_RESULT_OUTSIDE_SNAPSHOT = 2u,
    LV_RESULT_CONTACT_LIMIT = 4u,
    LV_RESULT_ECHO_LIMIT = 8u,
    LV_MAX_ECHOES = 4u,
    LV_MAX_CONTACTS = 16u
};

typedef struct LvVec3 { double x, y, z; } LvVec3;
typedef struct LvQuat { double x, y, z, w; } LvQuat;
typedef struct LvPose { LvVec3 position; LvQuat rotation; } LvPose;

typedef struct LvTriangle {
    uint32_t i0, i1, i2, surface_id;
    float reflectance, transmission;
} LvTriangle;

typedef struct LvInstance {
    uint32_t instance_id, mesh_id;
    LvPose start, end;
} LvInstance;

typedef struct LvShot {
    uint64_t shot_id, time_ns;
    LvVec3 local_direction;
    uint32_t laser, ring;
} LvShot;

typedef struct LvRay {
    uint64_t time_ns;
    LvVec3 origin, direction;
} LvRay;

typedef struct LvOptics {
    double min_range_m, max_range_m, min_signal;
} LvOptics;

typedef struct LvEcho {
    double distance_m, signal;
    LvVec3 normal;
    uint32_t instance_id, surface_id;
} LvEcho;

typedef struct LvResult {
    uint32_t flags, echo_count;
    LvEcho echoes[LV_MAX_ECHOES];
} LvResult;

enum {
    LV_PULSE_ALL = 0,
    LV_PULSE_FIRST = 1,
    LV_PULSE_STRONGEST = 2,
    LV_PULSE_STRONGEST_AND_LAST = 3,
    LV_PULSE_LAST = 4
};

typedef struct LvPulse {
    LvRay ray;
    uint64_t shot_id;
} LvPulse;

typedef struct LvPulseOptics {
    LvOptics gates;
    double beam_half_angle_rad, range_resolution_m, extinction_per_m, power_scale, range_noise_sigma_m;
    uint64_t seed;
    uint32_t return_mode, reserved;
} LvPulseOptics;

LV_API LvScene* lv_create(void);
LV_API void lv_destroy(LvScene* scene);

/* Copies geometry in mesh-local metres. Indices are zero-based. IDs are assigned by the scene. */
LV_API int32_t lv_add_mesh(LvScene* scene, const LvVec3* vertices, uint32_t vertex_count,
                           const LvTriangle* triangles, uint32_t triangle_count, uint32_t* mesh_id);

/* A static registration rejects vertex updates. An attachment has its own scene-local ID and
   keeps the static mesh alive after the source scene is destroyed. Keep source free of writers
   during attachment and use exclusive access to the destination, as for other scene writers. */
LV_API int32_t lv_add_static_mesh(LvScene* scene, const LvVec3* vertices, uint32_t vertex_count,
                                  const LvTriangle* triangles, uint32_t triangle_count, uint32_t* mesh_id);
LV_API int32_t lv_attach_static_mesh(LvScene* scene, const LvScene* source, uint32_t source_id,
                                     uint32_t* mesh_id);

/* Copies two dense mesh-local vertex frames in original index order. Samples are linear in
   [begin_ns, end_ns], held at the nearest endpoint outside it. A mesh ID shares this
   deformation across all its instances. A failed update preserves the previous state. */
LV_API int32_t lv_update_mesh_vertices(LvScene* scene, uint32_t mesh_id,
                                       const LvVec3* start_vertices, const LvVec3* end_vertices,
                                       uint32_t vertex_count, uint64_t begin_ns, uint64_t end_ns);

/* Replaces all instances on success. IDs must be distinct. Both endpoints of the time range are accepted. */
LV_API int32_t lv_set_snapshot(LvScene* scene, uint64_t begin_ns, uint64_t end_ns,
                               const LvInstance* instances, uint32_t instance_count);

/* Refits a previously set snapshot. The instance count and ordered instance and mesh IDs must match.
   All scene writers require exclusive access, including while querying the scene from worker threads. */
LV_API int32_t lv_refit_snapshot(LvScene* scene, uint64_t begin_ns, uint64_t end_ns,
                                 const LvInstance* instances, uint32_t instance_count);

/* Pass out=NULL, capacity=0 to query count. Uses [begin_ns, end_ns), 10 Hz, relative to the scanner epoch. */
LV_API int32_t lv_vlp16_schedule(uint64_t begin_ns, uint64_t end_ns, LvShot* out,
                                uint32_t capacity, uint64_t* needed);

/* Uses scanner axes X right, Y forward, Z up. Poses map from this frame to world. */
LV_API int32_t lv_sensor_rays(const LvShot* shots, uint32_t count, uint64_t begin_ns, uint64_t end_ns,
                              const LvPose* start, const LvPose* end, LvRay* out);

/* Reads only. Distinct output slices can be traced concurrently while the scene has no writers. */
LV_API int32_t lv_trace(const LvScene* scene, const LvRay* rays, uint32_t count,
                        const LvOptics* optics, LvResult* out);

/* Optional finite beam and receiver model. Outputs are in distance order. A shot ID must remain
   stable across batches to reproduce beam sampling and range noise. Set reserved to zero. */
LV_API int32_t lv_trace_pulses(const LvScene* scene, const LvPulse* pulses, uint32_t count,
                               const LvPulseOptics* optics, LvResult* out);

#ifdef __cplusplus
}
#endif

#endif
