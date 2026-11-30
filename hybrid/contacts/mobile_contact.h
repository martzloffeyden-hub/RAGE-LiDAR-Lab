#ifndef HYBRID_MOBILE_CONTACT_H
#define HYBRID_MOBILE_CONTACT_H

#include "../../softbody/softbody.h"

#if defined(_WIN32) && defined(MC_BUILD_DLL)
#define MC_API __declspec(dllexport)
#elif defined(_WIN32) && !defined(MC_STATIC)
#define MC_API __declspec(dllimport)
#else
#define MC_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t body_id;
    const SbVec3* begin_vertices;
    const SbVec3* end_vertices;
    const SbFace* faces;
    uint32_t vertex_count, face_count;
} McBodySweep;

typedef struct {
    uint64_t body_a, body_b;
    uint32_t face_a, face_b;
    double fraction;
    double weights_a[3], weights_b[3];
    SbVec3 position, normal;
    uint32_t feature, flags;
} McContact;

typedef struct { uint64_t body_pairs, bvh_pairs, face_pairs, required; } McStats;
typedef struct { uint64_t vertices, faces, axis_pairs, bvh_pairs, face_pairs; } McBudget;

enum { MC_OK = 0, MC_OVERFLOW = 1, MC_BUDGET = 2, MC_BAD_ARGUMENT = -1, MC_INTERNAL_ERROR = -2 };
enum { MC_VERTEX_FACE = 1, MC_EDGE_EDGE = 2, MC_INITIAL_EDGE_FACE = 3 };
enum { MC_INITIAL = 1, MC_COPLANAR = 2, MC_GRAZING = 4 };

MC_API uint32_t mc_abi_version(void);

/* All vertices are world metres at the same two times. Inputs remain immutable during the call.
   One earliest witness per face pair, sorted by time then body and face IDs. Body IDs are unique.
   MC_OVERFLOW gives the exact needed count and leaves contacts intact. Stats is required. */
MC_API int mc_detect(const McBodySweep* bodies, uint32_t body_count,
                     McContact* contacts, uint32_t capacity, McStats* stats);
/* Emits distinct witnesses in the earliest 1e-10 fraction band of each face pair. */
MC_API int mc_detect_manifold(const McBodySweep* bodies, uint32_t body_count,
                              McContact* contacts, uint32_t capacity, McStats* stats);
/* Emits distinct witnesses at all candidate feature times, including after an initial contact. */
MC_API int mc_detect_events(const McBodySweep* bodies, uint32_t body_count,
                            McContact* contacts, uint32_t capacity, McStats* stats);

/* Subtracts admitted work from budget. MC_BUDGET leaves contacts intact and reports only observed work,
   including a lower bound on required output when capacity was reached. Zero grants zero work. */
MC_API int mc_detect_events_limited(const McBodySweep* bodies, uint32_t body_count,
                                  McContact* contacts, uint32_t capacity, McStats* stats, McBudget* budget);

#ifdef __cplusplus
}
#endif
#endif
