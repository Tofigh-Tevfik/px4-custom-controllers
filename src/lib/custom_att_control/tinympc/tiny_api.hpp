/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#pragma once

#include "admm.hpp"

#ifdef __cplusplus
extern "C" {
#endif

int tiny_setup(TinySolver **solverp,
	       tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
	       tinytype rho, int nx, int nu, int N,
	       tiny_MatrixNxN x_min, tiny_MatrixNxN x_max, tiny_MatrixNuNm1 u_min, tiny_MatrixNuNm1 u_max,
	       int verbose);

int tiny_precompute_and_set_cache(TinyCache *cache,
				  tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
				  int nx, int nu, tinytype rho, int verbose);

void compute_sensitivity_matrices(TinyCache *cache,
				  tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
				  int nx, int nu, tinytype rho, int verbose);

int tiny_update_matrices_with_derivatives(TinyCache *cache, tinytype delta_rho);
int tiny_solve(TinySolver *solver);

int tiny_update_settings(TinySettings *settings,
			 tinytype abs_pri_tol, tinytype abs_dua_tol,
			 int max_iter, int check_termination,
			 int en_state_bound, int en_input_bound);
int tiny_set_default_settings(TinySettings *settings);
int tiny_set_freeze_riccati(TinySolver *solver, int freeze_riccati);
int tiny_set_riccati_budget(TinySolver *solver, int max_iter, tinytype tol);

int tiny_set_x0(TinySolver *solver, tiny_VectorNx x0);
int tiny_set_x_ref(TinySolver *solver, tiny_MatrixNxN x_ref);
int tiny_set_u_ref(TinySolver *solver, tiny_MatrixNuNm1 u_ref);

int tiny_set_dynamics_matrices(TinySolver *solver, tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, int verbose);

int tiny_set_attitude_dynamics(TinySolver *solver,
			       tinytype qw, tinytype qx, tinytype qy, tinytype qz,
			       tinytype wx, tinytype wy, tinytype wz,
			       tinytype Ts, int normalize_quaternion, int verbose);

void tiny_initialize_sensitivity_matrices(TinySolver *solver);

#ifdef __cplusplus
}
#endif
