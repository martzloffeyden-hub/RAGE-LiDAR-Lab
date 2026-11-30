#ifndef HYBRID_EXCHANGE_H
#define HYBRID_EXCHANGE_H

#include <stdint.h>

#if defined(_WIN32) && defined(HY_BUILD_DLL)
#define HY_API __declspec(dllexport)
#elif defined(_WIN32) && !defined(HY_STATIC)
#define HY_API __declspec(dllimport)
#else
#define HY_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct HyExchange HyExchange;
typedef struct { double x, y, z; } HyVec3;
typedef struct { double x, y, z, w; } HyQuat;
typedef struct { uint32_t id, generation; } HyKey;

/* World SI quantities. The unit quaternion maps body-local principal axes to world. */
typedef struct {
    HyKey key;
    HyVec3 com, velocity, omega;
    HyQuat rotation;
    HyVec3 inverse_principal_inertia;
    double inverse_mass;
} HyDof;

enum { HY_MAX_WEIGHTS = 12 };
typedef struct {
    HyVec3 point;
    uint32_t count;
    uint32_t index[HY_MAX_WEIGHTS];
    double weight[HY_MAX_WEIGHTS];
} HyAnchor;

enum { HY_UNILATERAL = 0, HY_BILATERAL = 1, HY_OBSERVE_ONLY = 2 };
/* The direction is unit length, B to A. A unilateral row permits separating motion.
 * Use the same world witness on both anchors for passive collision. Impulse limit is N*s.
 * regularization adds to inverse effective mass, in 1/kg. */
typedef struct {
    HyAnchor a, b;
    HyVec3 direction;
    double target_mps, regularization, impulse_limit;
    uint32_t mode;
} HyRow;

typedef struct { HyKey key; HyVec3 linear_ns, angular_nms; } HyImpulse;
typedef struct { uint32_t normal_row; double coefficient; } HyCoulomb;
typedef struct {
    uint32_t active_rows, observed_rows, clipped_rows, unresponsive_rows;
    double max_speed_residual_mps;
} HySolveStats;

typedef struct { uint64_t epoch_ns; uint32_t step_hz, max_steps_per_observation; } HyClockConfig;
typedef struct {
    uint64_t tick, begin_ns, end_ns, due_steps, token;
    uint32_t ready_steps;
} HyWindow;

enum {
    HY_OK = 0, HY_NO_STEP = 1, HY_BUSY = 2, HY_STALE = 3, HY_FAULTED = 4,
    HY_BAD_ARGUMENT = -1, HY_NONFINITE = -2, HY_INTERNAL_ERROR = -3
};
enum { HY_APPLIED = 0, HY_NOT_APPLIED = 1, HY_UNCERTAIN = 2 };

HY_API uint32_t hy_abi_version(void);
/* Calculates an ordered impulse batch without mutating input. output has dof_count entries.
 * Each active DOF has a distinct id and a nonzero generation. */
HY_API int hy_solve(const HyDof* dofs, uint32_t dof_count, const HyRow* rows, uint32_t row_count,
                    uint32_t iterations, HyImpulse* output, HySolveStats* stats);
/* A normal row is followed by two orthogonal bilateral tangent rows with the same anchors.
 * Their combined impulse is limited to coefficient * normal impulse. Optional row_ns has row_count entries. */
HY_API int hy_solve_coulomb(const HyDof* dofs, uint32_t dof_count, const HyRow* rows, uint32_t row_count,
                            const HyCoulomb* contacts, uint32_t contact_count, uint32_t iterations,
                            HyImpulse* output, HySolveStats* stats, double* row_ns);
/* Clock and exchange have one owner thread. A token is unique for the lifetime of that exchange. */
HY_API int hy_create(const HyClockConfig* config, HyExchange** exchange);
HY_API void hy_destroy(HyExchange* exchange);
HY_API int hy_observe(HyExchange* exchange, uint64_t now_ns, HyWindow* window);
/* Exact sampled time and tick guard against replaying a stale host pose. */
HY_API int hy_prepare(HyExchange* exchange, uint64_t tick, uint64_t sampled_begin_ns,
                      const HyDof* dofs, uint32_t dof_count, const HyRow* rows, uint32_t row_count,
                      uint32_t iterations, HyImpulse* output, HySolveStats* stats, HyWindow* offer);
/* APPLIED acknowledges both sides; NOT_APPLIED certifies zero side effects.
 * UNCERTAIN retires the token and blocks further offers until reconciliation. */
HY_API int hy_finish(HyExchange* exchange, uint64_t token, uint32_t disposition);
/* Caller explicitly reconciles both authorities and discards elapsed fixed windows. */
HY_API int hy_rebase(HyExchange* exchange, uint64_t observed_ns, uint64_t* discarded_steps);

#ifdef __cplusplus
}
#endif
#endif
