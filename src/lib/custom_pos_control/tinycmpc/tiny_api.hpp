#pragma once

#include "admm.hpp"

#ifdef __cplusplus
extern "C" {
#endif

int tiny_setup(TinySolver** solverp,
                tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
                tinytype rho, int nx, int nu, int N,
                tiny_MatrixNxNh x_min, tiny_MatrixNxNh x_max, tiny_MatrixNuNhm1 u_min, tiny_MatrixNuNhm1 u_max,
                int verbose);
int tiny_precompute_and_set_cache(TinyCache *cache, 
                                    tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
                                    int nx, int nu, tinytype rho, int verbose);

void compute_sensitivity_matrices(TinyCache *cache,
                                 tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
                                 int nx, int nu, tinytype rho, int verbose);

int tiny_update_matrices_with_derivatives(TinyCache *cache, tinytype delta_rho);
int tiny_solve(TinySolver *solver);

int tiny_update_settings(TinySettings* settings,
                            tinytype abs_pri_tol, tinytype abs_dua_tol, 
                            int max_iter, int check_termination, 
                            int en_state_bound, int en_input_bound);
int tiny_set_default_settings(TinySettings* settings);

int tiny_set_x0(TinySolver* solver, tiny_VectorNx x0);
int tiny_set_x_ref(TinySolver* solver, tiny_MatrixNxNh x_ref);
int tiny_set_u_ref(TinySolver* solver, tiny_MatrixNuNhm1 u_ref);
int tiny_set_state_weights_uniform(TinySolver *solver, tiny_VectorNx q_state_weights);
int tiny_set_state_weights_horizon(TinySolver *solver, tiny_MatrixNxNh q_state_weights);
// Finite-horizon Riccati pass over Q_stage (stage gains for the ADMM passes; sets cache->use_stage_gains).
int tiny_update_stage_riccati(TinySolver *solver);
// Full Riccati recompute: full = 1 recomputes Kinf, Pinf, Quu_inv and AmBKt
// from the mean stage weights over the horizon, with the same iteration as tiny_precompute_and_set_cache;
// full = 0 restores the nominal cache.
int tiny_update_terminal_riccati(TinySolver *solver, int full);

/**
 * Initialize sensitivity matrices for adaptive rho
 * 
 * @param solver Pointer to solver
 */
void tiny_initialize_sensitivity_matrices(TinySolver *solver);

#ifdef __cplusplus
}
#endif
