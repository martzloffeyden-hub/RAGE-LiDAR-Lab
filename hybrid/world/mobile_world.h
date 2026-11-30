#ifndef HYBRID_MOBILE_WORLD_H
#define HYBRID_MOBILE_WORLD_H

#include "../contacts/mobile_contact.h"

#if defined(_WIN32) && defined(MW_BUILD_DLL)
#define MW_API __declspec(dllexport)
#elif defined(_WIN32)
#define MW_API __declspec(dllimport)
#else
#define MW_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct MwWorld MwWorld;
typedef struct {
    SbVec3 gravity;
    double static_friction, minimum_tet_ratio;
    double restitution, witness_tolerance_m, speed_tolerance_mps, impulse_limit_ns;
    uint32_t solver_iterations, contact_iterations, max_trials, max_events, max_witnesses;
    McBudget ccd_budget;
} MwConfig;
typedef struct {
    uint32_t trials, events, splits, pieces;
    double maximum_witness_gap_m, normal_impulse_ns, maximum_speed_residual_mps;
} MwStats;
typedef struct { uint64_t body_id; uint32_t node; SbVec3 impulse_ns; } MwNodeImpulse;
typedef struct {
    double friction;
} MwContactPolicy;
typedef struct {
    uint32_t intervals, rows;
    double normal_ns, tangential_ns;
} MwSupportStats;

enum { MW_OK = 0, MW_STALE = 1, MW_UNRESOLVED = 2, MW_BUDGET = 3, MW_BAD_ARGUMENT = -1, MW_INTERNAL = -2 };

MW_API uint32_t mw_abi_version(void);
MW_API int mw_create(const MwConfig* config, uint64_t epoch_ns, MwWorld** output);
/* Enables persistent planar support with Coulomb friction. Impact-only callers keep mw_create. */
MW_API int mw_create_with_support(const MwConfig* config, const MwContactPolicy* policy,
                                  uint64_t epoch_ns, MwWorld** output);
MW_API void mw_destroy(MwWorld* world);
/* The caller owns one world thread. Register different body IDs before the first committed step. */
MW_API int mw_add_body(MwWorld* world, uint64_t id, const SbModel* model);
/* Strictly contiguous windows in nanoseconds. Failed trials restore all bodies and the previous history. */
MW_API int mw_step(MwWorld* world, uint64_t begin_ns, uint64_t end_ns, MwStats* stats);
/* Commands act at begin_ns. Invalid or unresolved batches leave both commands and physics uncommitted. */
MW_API int mw_step_with_impulses(MwWorld* world, uint64_t begin_ns, uint64_t end_ns,
                                const MwNodeImpulse* impulses, uint32_t impulse_count, MwStats* stats);
MW_API int mw_copy_nodes(const MwWorld* world, uint64_t id, SbNode* output, uint32_t node_count);
MW_API int mw_copy_beams(const MwWorld* world, uint64_t id, SbBeamState* output, uint32_t beam_count);
/* Support reactions from the last successfully committed step. */
MW_API int mw_copy_support_stats(const MwWorld* world, MwSupportStats* output);
/* The last successful step retains pieces+1 ordered endpoints. Positions are world metres. */
MW_API int mw_frame_time(const MwWorld* world, uint32_t index, uint64_t* time_ns);
MW_API int mw_copy_frame(const MwWorld* world, uint32_t index, uint64_t body_id,
                        uint32_t surface, SbVec3* output, uint32_t vertex_count);

#ifdef __cplusplus
}
#endif
#endif
