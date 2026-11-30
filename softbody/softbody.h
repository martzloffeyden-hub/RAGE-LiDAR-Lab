#ifndef SOFTBODY_V_LAB_H
#define SOFTBODY_V_LAB_H

#include <stdint.h>

#if defined(_WIN32) && defined(SB_BUILD_DLL)
#define SB_API __declspec(dllexport)
#elif defined(_WIN32) && !defined(SB_STATIC)
#define SB_API __declspec(dllimport)
#else
#define SB_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SbCore SbCore;
typedef struct { double x, y, z; } SbVec3;
typedef struct { SbVec3 position, velocity; double mass; } SbNode;
typedef struct {
    uint32_t a, b;
    double stiffness, damping, yield_force, break_force;
    double maximum_plastic_strain;
} SbBeam;
typedef struct { uint32_t v[4]; } SbTet;
typedef struct { uint32_t v[3]; } SbFace;
typedef struct { uint32_t node[4]; double weight[4]; } SbBinding;
typedef struct { SbVec3 v[3]; } SbWorldTriangle;

typedef struct {
    const SbBinding* bindings;
    uint32_t vertex_count;
    const SbFace* faces;
    uint32_t face_count;
} SbSurface;

typedef struct {
    const SbNode* nodes;
    uint32_t node_count;
    const SbBeam* beams;
    uint32_t beam_count;
    const SbTet* tetrahedra;
    uint32_t tetrahedron_count;
    SbSurface visual, collision;
    const SbWorldTriangle* world;
    uint32_t world_triangle_count;
} SbModel;

typedef struct {
    double dt;
    SbVec3 gravity;
    double friction;
    double minimum_tet_ratio;
    uint32_t iterations;
} SbStepConfig;

typedef struct {
    SbVec3 world_impulse;
    SbVec3 momentum;
    double kinetic_j, elastic_j, gravity_potential_j, released_elastic_j;
    double min_signed_tet_ratio;
    double max_contact_depth_m;
    uint32_t contacts, new_breaks, changed_rest, inverted_tetrahedra;
} SbStepStats;

typedef struct { double rest_length_m; uint32_t active; } SbBeamState;
typedef struct { double distance_m; SbVec3 point, normal; uint32_t face; } SbRayHit;

typedef struct {
    uint64_t bvh_nodes_visited, point_triangle_tests, face_triangle_tests;
    uint32_t point_contacts, static_vertex_contacts, edge_contacts;
    double first_contact_fraction;
} SbCcdStats;

enum { SB_OK = 0, SB_MISS = 1, SB_BAD_ARGUMENT = -1, SB_INTERNAL_ERROR = -2, SB_NONFINITE = -3 };
enum { SB_VISUAL = 0, SB_COLLISION = 1, SB_REST_COLLISION = 2 };

SB_API uint32_t sb_abi_version(void);
SB_API int sb_create(const SbModel* model, SbCore** core);
SB_API void sb_destroy(SbCore* core);
SB_API int sb_step(SbCore* core, const SbStepConfig* config, SbStepStats* output);
SB_API int sb_add_impulse(SbCore* core, uint32_t node, SbVec3 impulse);
SB_API int sb_copy_nodes(const SbCore* core, SbNode* output, uint32_t count);
SB_API int sb_copy_beams(const SbCore* core, SbBeamState* output, uint32_t count);
SB_API int sb_copy_vertices(const SbCore* core, uint32_t surface, SbVec3* output, uint32_t count);
SB_API int sb_copy_ccd_stats(const SbCore* core, SbCcdStats* output);
SB_API int sb_raycast(const SbCore* core, uint32_t surface, SbVec3 origin, SbVec3 direction,
                      double max_distance_m, SbRayHit* output);

#ifdef __cplusplus
}
#endif
#endif
