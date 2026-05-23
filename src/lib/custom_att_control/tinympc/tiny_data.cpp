/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

/*
 * Runtime TinyMPC storage and defaults for PX4 attitude MPC.
 */

#include "tiny_data.hpp"
#include "tiny_api.hpp"

#include <px4_platform_common/log.h>

#ifdef __cplusplus
extern "C" {
#endif

namespace
{

TinySolution tinympc_solution {};
TinyCache tinympc_cache {};
TinySettings tinympc_settings {};
TinyWorkspace tinympc_work {};

constexpr tinytype k_default_rho = static_cast<tinytype>(25.0f);
constexpr tinytype k_state_bound = static_cast<tinytype>(1e17f);

void initialize_solution(TinySolution &solution)
{
	solution.iter = 0;
	solution.solved = 0;
	solution.x.setZero();
	solution.u.setZero();
}

void initialize_settings(TinySettings &settings)
{
	(void)tiny_set_default_settings(&settings);
	settings.abs_pri_tol = static_cast<tinytype>(1e-2f);
	settings.abs_dua_tol = static_cast<tinytype>(1e-2f);
	settings.max_iter = 25;
	settings.check_termination = 1;
	settings.en_state_bound = 1;
	settings.en_input_bound = 1;
}

void initialize_workspace(TinyWorkspace &work)
{
	work.nx = TINY_NX;
	work.nu = TINY_NU;
	work.N = TINY_N;

	work.x.setZero();
	work.u.setZero();
	work.q.setZero();
	work.r.setZero();
	work.p.setZero();
	work.d.setZero();
	work.v.setZero();
	work.vnew.setZero();
	work.z.setZero();
	work.znew.setZero();
	work.g.setZero();
	work.y.setZero();

	work.Q.setZero();
	work.Q(0) = static_cast<tinytype>(0.0f);
	work.Q(1) = static_cast<tinytype>(600.0f);
	work.Q(2) = static_cast<tinytype>(600.0f);
	work.Q(3) = static_cast<tinytype>(30.0f);

	work.R.setZero();
	work.R(0) = static_cast<tinytype>(20.2f);
	work.R(1) = static_cast<tinytype>(20.2f);
	work.R(2) = static_cast<tinytype>(20.2f);

	work.Adyn.setIdentity();

	work.Bdyn.setZero();
	work.Bdyn(1, 0) = static_cast<tinytype>(0.002f);
	work.Bdyn(2, 1) = static_cast<tinytype>(0.002f);
	work.Bdyn(3, 2) = static_cast<tinytype>(0.002f);

	for (int k = 0; k < TINY_N; k++) {
		for (int i = 0; i < TINY_NX; i++) {
			work.x_min(i, k) = -k_state_bound;
			work.x_max(i, k) = k_state_bound;
		}
	}

	for (int k = 0; k < TINY_NM1; k++) {
		work.u_min(0, k) = static_cast<tinytype>(-6.0f);
		work.u_min(1, k) = static_cast<tinytype>(-6.0f);
		work.u_min(2, k) = static_cast<tinytype>(-6.0f);
		work.u_max(0, k) = static_cast<tinytype>(6.0f);
		work.u_max(1, k) = static_cast<tinytype>(6.0f);
		work.u_max(2, k) = static_cast<tinytype>(6.0f);
	}

	work.Xref.setZero();
	work.Uref.setZero();
	work.Qu.setZero();

	work.primal_residual_state = static_cast<tinytype>(0.0f);
	work.primal_residual_input = static_cast<tinytype>(0.0f);
	work.dual_residual_state = static_cast<tinytype>(0.0f);
	work.dual_residual_input = static_cast<tinytype>(0.0f);
	work.status = 0;
	work.iter = 0;
}

} // namespace

TinySolver tiny_solver = {&tinympc_solution, &tinympc_settings, &tinympc_cache, &tinympc_work};

int tiny_initialize_runtime_defaults(void)
{
	initialize_solution(tinympc_solution);
	initialize_settings(tinympc_settings);
	initialize_workspace(tinympc_work);

	tiny_solver.solution = &tinympc_solution;
	tiny_solver.cache = &tinympc_cache;
	tiny_solver.settings = &tinympc_settings;
	tiny_solver.work = &tinympc_work;

	(void)tiny_set_freeze_riccati(&tiny_solver, 1);
	(void)tiny_set_riccati_budget(&tiny_solver, 2, static_cast<tinytype>(1e-3f));

	const tiny_MatrixNxNx Q = matrix::diag<tinytype, TINY_NX>(tinympc_work.Q);
	const tiny_MatrixNuNu R = matrix::diag<tinytype, TINY_NU>(tinympc_work.R);

	const int ret = tiny_precompute_and_set_cache(&tinympc_cache,
		      tinympc_work.Adyn,
		      tinympc_work.Bdyn,
		      Q,
		      R,
		      tinympc_work.nx,
		      tinympc_work.nu,
		      k_default_rho,
		      0);

	if (ret != 0) {
		PX4_ERR("TinyMPC cache initialization failed (%d)", ret);
		return ret;
	}

	if (tinympc_settings.adaptive_rho) {
		tiny_initialize_sensitivity_matrices(&tiny_solver);
	}

	return 0;
}

#ifdef __cplusplus
}
#endif
