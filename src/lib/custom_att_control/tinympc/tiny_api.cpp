/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#include "tiny_api.hpp"
#include "tiny_api_constants.hpp"
#include "attitude_dynamics.hpp"

#include <math.h>
#include <stddef.h>
#include <px4_platform_common/log.h>

#ifndef TINY_ENABLE_INFO_LOGS
#define TINY_ENABLE_INFO_LOGS 0
#endif

#if TINY_ENABLE_INFO_LOGS
#define TINY_INFO_LOG PX4_INFO
#else
#define TINY_INFO_LOG(...) do {} while (0)
#endif

static int check_dimension(const char *name, const char *item, int actual, int expected)
{
	if (actual != expected) {
		PX4_ERR("%s has %d %s. Expected %d.", name, actual, item, expected);
		return 1;
	}

	return 0;
}

#if TINY_ENABLE_INFO_LOGS
template<typename MatrixT>
static void log_matrix(const char *name, const MatrixT &m)
{
	char buf[2048] {};
	m.write_string(buf, sizeof(buf));
	TINY_INFO_LOG("%s = %s", name, buf);
}
#else
template<typename MatrixT>
static void log_matrix(const char *, const MatrixT &)
{
}
#endif

static int normalize_quaternion(tinytype &qw, tinytype &qx, tinytype &qy, tinytype &qz)
{
	const tinytype norm_q = static_cast<tinytype>(sqrt(static_cast<double>(qw * qw + qx * qx + qy * qy + qz * qz)));

	if (norm_q <= static_cast<tinytype>(1e-12f)) {
		PX4_ERR("Quaternion norm is too small for normalization");
		return 1;
	}

	qw /= norm_q;
	qx /= norm_q;
	qy /= norm_q;
	qz /= norm_q;
	return 0;
}

static tiny_MatrixNxNx make_diag_nx(const tiny_VectorNx &v)
{
	return matrix::diag<tinytype, TINY_NX>(v);
}

static tiny_MatrixNuNu make_diag_nu(const tiny_VectorNu &v)
{
	return matrix::diag<tinytype, TINY_NU>(v);
}

#ifdef __cplusplus
extern "C" {
#endif

int tiny_setup(TinySolver **solverp,
	       tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
	       tinytype rho, int nx, int nu, int N,
	       tiny_MatrixNxN x_min, tiny_MatrixNxN x_max, tiny_MatrixNuNm1 u_min, tiny_MatrixNuNm1 u_max,
	       int verbose)
{
	TinySolution *solution = new TinySolution();
	TinyCache *cache = new TinyCache();
	TinySettings *settings = new TinySettings();
	TinyWorkspace *work = new TinyWorkspace();
	TinySolver *solver = new TinySolver();

	solver->solution = solution;
	solver->cache = cache;
	solver->settings = settings;
	solver->work = work;
	*solverp = solver;

	// Initialize cache to a known state (avoid warm-starting from garbage).
	cache->rho = static_cast<tinytype>(-1.0f);
	cache->Kinf.setZero();
	cache->Pinf.setZero();
	cache->Quu_inv.setZero();
	cache->AmBKt.setZero();
	cache->C1.setZero();
	cache->C2.setZero();
	cache->dKinf_drho.setZero();
	cache->dPinf_drho.setZero();
	cache->dC1_drho.setZero();
	cache->dC2_drho.setZero();

	int status = 0;
	status |= check_dimension("State count (nx)", "value", nx, TINY_NX);
	status |= check_dimension("Input count (nu)", "value", nu, TINY_NU);
	status |= check_dimension("Horizon length (N)", "value", N, TINY_N);

	if (status != 0) {
		return status;
	}

	solution->iter = 0;
	solution->solved = 0;
	solution->x.setZero();
	solution->u.setZero();

	tiny_set_default_settings(settings);

	work->nx = TINY_NX;
	work->nu = TINY_NU;
	work->N = TINY_N;

	work->x.setZero();
	work->u.setZero();
	work->q.setZero();
	work->r.setZero();
	work->p.setZero();
	work->d.setZero();
	work->v.setZero();
	work->vnew.setZero();
	work->z.setZero();
	work->znew.setZero();
	work->g.setZero();
	work->y.setZero();

	const tiny_MatrixNxNx Q1 = tiny_MatrixNxNx(Q + rho * matrix::eye<tinytype, TINY_NX>());
	const tiny_MatrixNuNu R1 = tiny_MatrixNuNu(R + rho * matrix::eye<tinytype, TINY_NU>());

	work->Q = Q1.diag();
	work->R = R1.diag();
	work->Adyn = Adyn;
	work->Bdyn = Bdyn;

	work->x_min = x_min;
	work->x_max = x_max;
	work->u_min = u_min;
	work->u_max = u_max;

	work->Xref.setZero();
	work->Uref.setZero();
	work->Qu.setZero();

	work->primal_residual_state = 0;
	work->primal_residual_input = 0;
	work->dual_residual_state = 0;
	work->dual_residual_input = 0;
	work->status = 0;
	work->iter = 0;

	status = tiny_precompute_and_set_cache(cache,
				       Adyn,
				       Bdyn,
				       matrix::diag<tinytype, TINY_NX>(work->Q),
				       matrix::diag<tinytype, TINY_NU>(work->R),
				       nx,
				       nu,
				       rho,
				       verbose);
	if (status != 0) {
		return status;
	}

	if (settings->adaptive_rho) {
		tiny_initialize_sensitivity_matrices(solver);
	}

	return 0;
}

static int tiny_precompute_and_set_cache_impl(TinyCache *cache,
					      tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn,
					      tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
					      int nx, int nu, tinytype rho,
					      int max_iter, tinytype tol, int verbose)
{
	if (!cache) {
		PX4_ERR("Error in tiny_precompute_and_set_cache: cache is nullptr");
		return 1;
	}

	int status = 0;
	status |= check_dimension("State count (nx)", "value", nx, TINY_NX);
	status |= check_dimension("Input count (nu)", "value", nu, TINY_NU);

	if (status != 0) {
		return status;
	}

	const tiny_MatrixNxNx Q1 = tiny_MatrixNxNx(Q + rho * matrix::eye<tinytype, TINY_NX>());
	const tiny_MatrixNuNu R1 = tiny_MatrixNuNu(R + rho * matrix::eye<tinytype, TINY_NU>());

	if (verbose) {
		log_matrix("A", Adyn);
		log_matrix("B", Bdyn);
		log_matrix("Q", Q1);
		log_matrix("R", R1);
		TINY_INFO_LOG("rho = %.6f", static_cast<double>(rho));
	}

	tiny_MatrixNuNx Ktp1;
	tiny_MatrixNxNx Ptp1;

	const bool warm_start_allowed = (TINY_RICCATI_WARM_START != 0)
					&& (cache->rho > static_cast<tinytype>(0.0f));
	if (warm_start_allowed) {
		Ktp1 = cache->Kinf;
		Ptp1 = cache->Pinf;
	} else {
		Ktp1.setZero();
		Ptp1 = rho * matrix::eye<tinytype, TINY_NX>();
	}

	tiny_MatrixNuNx Kinf;
	Kinf.setZero();
	tiny_MatrixNxNx Pinf;
	Pinf.setZero();

	const int iter_cap = (max_iter > 0) ? max_iter : 1;
	const tinytype tol_cap = (tol > static_cast<tinytype>(0.0f)) ? tol : static_cast<tinytype>(TINY_RICCATI_TOL);

	for (int i = 0; i < iter_cap; ++i) {
		const tiny_MatrixNuNu Quu = tiny_MatrixNuNu(R1 + Bdyn.transpose() * Ptp1 * Bdyn);
		const tiny_MatrixNuNu Quu_inv = Quu.I();

		Kinf = Quu_inv * Bdyn.transpose() * Ptp1 * Adyn;
		Pinf = tiny_MatrixNxNx(Q1 + Adyn.transpose() * Ptp1 * (Adyn - Bdyn * Kinf));

		if ((Kinf - Ktp1).abs().max() < tol_cap) {
			if (verbose) {
				TINY_INFO_LOG("Kinf converged after %d iterations", i + 1);
			}

			break;
		}

		Ktp1 = Kinf;
		Ptp1 = Pinf;
	}

	const tiny_MatrixNuNu Quu_inv = tiny_MatrixNuNu(R1 + Bdyn.transpose() * Pinf * Bdyn).I();
	const tiny_MatrixNxNx AmBKt = tiny_MatrixNxNx((Adyn - Bdyn * Kinf).transpose());

	if (verbose) {
		log_matrix("Kinf", Kinf);
		log_matrix("Pinf", Pinf);
		log_matrix("Quu_inv", Quu_inv);
		log_matrix("AmBKt", AmBKt);
		TINY_INFO_LOG("Precomputation finished");
	}

	cache->rho = rho;
	cache->Kinf = Kinf;
	cache->Pinf = Pinf;
	cache->Quu_inv = Quu_inv;
	cache->AmBKt = AmBKt;
	cache->C1 = Quu_inv;
	cache->C2 = AmBKt;
	cache->dKinf_drho.setZero();
	cache->dPinf_drho.setZero();
	cache->dC1_drho.setZero();
	cache->dC2_drho.setZero();

	return 0;
}

int tiny_precompute_and_set_cache(TinyCache *cache,
				  tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
				  int nx, int nu, tinytype rho, int verbose)
{
	const int max_iter = (TINY_RICCATI_MAX_ITER > 0) ? TINY_RICCATI_MAX_ITER : 1;
	const tinytype tol = static_cast<tinytype>(TINY_RICCATI_TOL);
	return tiny_precompute_and_set_cache_impl(cache,
					  Adyn,
					  Bdyn,
					  Q,
					  R,
					  nx,
					  nu,
					  rho,
					  max_iter,
					  tol,
					  verbose);
}

static int tiny_update_cache_fast(TinyCache *cache,
				  tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn,
				  tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
				  int nx, int nu, tinytype rho, int verbose)
{
	(void)Q;

	if (!cache) {
		PX4_ERR("Error in tiny_update_cache_fast: cache is nullptr");
		return 1;
	}

	int status = 0;
	status |= check_dimension("State count (nx)", "value", nx, TINY_NX);
	status |= check_dimension("Input count (nu)", "value", nu, TINY_NU);

	if (status != 0) {
		return status;
	}

	const tiny_MatrixNuNu R1 = tiny_MatrixNuNu(R + rho * matrix::eye<tinytype, TINY_NU>());
	const tiny_MatrixNuNu Quu = tiny_MatrixNuNu(R1 + Bdyn.transpose() * cache->Pinf * Bdyn);
	const tiny_MatrixNuNu Quu_inv = Quu.I();
	const tiny_MatrixNxNx AmBKt = tiny_MatrixNxNx((Adyn - Bdyn * cache->Kinf).transpose());

	if (verbose) {
		TINY_INFO_LOG("Fast cache update (Riccati frozen)");
		log_matrix("Quu_inv", Quu_inv);
		log_matrix("AmBKt", AmBKt);
	}

	cache->rho = rho;
	cache->Quu_inv = Quu_inv;
	cache->AmBKt = AmBKt;
	cache->C1 = Quu_inv;
	cache->C2 = AmBKt;

	return 0;
}

int tiny_solve(TinySolver *solver)
{
	return solve(solver);
}

int tiny_update_settings(TinySettings *settings,
			 tinytype abs_pri_tol, tinytype abs_dua_tol,
			 int max_iter, int check_termination,
			 int en_state_bound, int en_input_bound)
{
	if (!settings) {
		PX4_ERR("Error in tiny_update_settings: settings is nullptr");
		return 1;
	}

	settings->abs_pri_tol = abs_pri_tol;
	settings->abs_dua_tol = abs_dua_tol;
	settings->max_iter = max_iter;
	settings->check_termination = check_termination;
	settings->en_state_bound = en_state_bound;
	settings->en_input_bound = en_input_bound;
	return 0;
}

int tiny_set_default_settings(TinySettings *settings)
{
	if (!settings) {
		PX4_ERR("Error in tiny_set_default_settings: settings is nullptr");
		return 1;
	}

	settings->abs_pri_tol = TINY_DEFAULT_ABS_PRI_TOL;
	settings->abs_dua_tol = TINY_DEFAULT_ABS_DUA_TOL;
	settings->max_iter = TINY_DEFAULT_MAX_ITER;
	settings->check_termination = TINY_DEFAULT_CHECK_TERMINATION;
	settings->en_state_bound = TINY_DEFAULT_EN_STATE_BOUND;
	settings->en_input_bound = TINY_DEFAULT_EN_INPUT_BOUND;
	settings->adaptive_rho = 0;
	settings->adaptive_rho_min = 1.0;
	settings->adaptive_rho_max = 100.0;
	settings->adaptive_rho_enable_clipping = 1;
	settings->freeze_riccati = 0;
	settings->riccati_iter_budget = 0;
	settings->riccati_tol = static_cast<tinytype>(TINY_RICCATI_TOL);
	return 0;
}

int tiny_set_freeze_riccati(TinySolver *solver, int freeze_riccati)
{
	if (!solver || !solver->settings) {
		PX4_ERR("Error in tiny_set_freeze_riccati: solver/settings is nullptr");
		return 1;
	}

	solver->settings->freeze_riccati = freeze_riccati ? 1 : 0;
	return 0;
}

int tiny_set_riccati_budget(TinySolver *solver, int max_iter, tinytype tol)
{
	if (!solver || !solver->settings) {
		PX4_ERR("Error in tiny_set_riccati_budget: solver/settings is nullptr");
		return 1;
	}

	solver->settings->riccati_iter_budget = max_iter;
	if (tol > static_cast<tinytype>(0.0f)) {
		solver->settings->riccati_tol = tol;
	}
	return 0;
}

int tiny_set_x0(TinySolver *solver, tiny_VectorNx x0)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_x0: solver is nullptr");
		return 1;
	}

	solver->work->x.col(0) = x0;
	return 0;
}

int tiny_set_x_ref(TinySolver *solver, tiny_MatrixNxN x_ref)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_x_ref: solver is nullptr");
		return 1;
	}

	solver->work->Xref = x_ref;
	return 0;
}

int tiny_set_u_ref(TinySolver *solver, tiny_MatrixNuNm1 u_ref)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_u_ref: solver is nullptr");
		return 1;
	}

	solver->work->Uref = u_ref;
	return 0;
}

void compute_sensitivity_matrices(TinyCache *cache,
				  tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
				  int nx, int nu, tinytype rho, int verbose)
{
	(void)cache;
	(void)Adyn;
	(void)Bdyn;
	(void)Q;
	(void)R;
	(void)nx;
	(void)nu;
	(void)rho;
	(void)verbose;
}

int tiny_update_matrices_with_derivatives(TinyCache *cache, tinytype delta_rho)
{
	if (!cache) {
		PX4_ERR("Error in tiny_update_matrices_with_derivatives: cache is nullptr");
		return 1;
	}

	cache->Kinf = cache->Kinf + delta_rho * cache->dKinf_drho;
	cache->Pinf = cache->Pinf + delta_rho * cache->dPinf_drho;
	cache->C1 = cache->C1 + delta_rho * cache->dC1_drho;
	cache->C2 = cache->C2 + delta_rho * cache->dC2_drho;
	cache->rho += delta_rho;
	return 0;
}

int tiny_set_dynamics_matrices(TinySolver *solver,
			       tiny_MatrixNxNx Adyn,
			       tiny_MatrixNxNu Bdyn,
			       int verbose)
{
	if (!solver || !solver->work || !solver->cache) {
		PX4_ERR("Error in tiny_set_dynamics_matrices: solver/work/cache is nullptr");
		return 1;
	}

	const int nx = solver->work->nx;
	const int nu = solver->work->nu;

	solver->work->Adyn = Adyn;
	solver->work->Bdyn = Bdyn;

	// Recompute Riccati/cache terms for the updated linearized model.
	// If freeze_riccati is enabled, keep Kinf/Pinf fixed and only update
	// lightweight cache terms.
	if (solver->settings && solver->settings->freeze_riccati) {
		const bool cache_initialized = solver->cache->rho > static_cast<tinytype>(0.0f);

		if (cache_initialized) {
			if (solver->settings->riccati_iter_budget > 0) {
				const tinytype tol = solver->settings->riccati_tol;
				return tiny_precompute_and_set_cache_impl(solver->cache,
								solver->work->Adyn,
								solver->work->Bdyn,
								make_diag_nx(solver->work->Q),
								make_diag_nu(solver->work->R),
								nx,
								nu,
								solver->cache->rho,
								solver->settings->riccati_iter_budget,
								tol,
								verbose);
			}

			return tiny_update_cache_fast(solver->cache,
						      solver->work->Adyn,
						      solver->work->Bdyn,
						      make_diag_nx(solver->work->Q),
						      make_diag_nu(solver->work->R),
						      nx,
						      nu,
						      solver->cache->rho,
						      verbose);
		}
	}

	return tiny_precompute_and_set_cache(solver->cache,
				     solver->work->Adyn,
				     solver->work->Bdyn,
				     make_diag_nx(solver->work->Q),
				     make_diag_nu(solver->work->R),
				     nx,
				     nu,
				     solver->cache->rho,
				     verbose);
}

int tiny_set_attitude_dynamics(TinySolver *solver,
			       tinytype qw,
			       tinytype qx,
			       tinytype qy,
			       tinytype qz,
			       tinytype wx,
			       tinytype wy,
			       tinytype wz,
			       tinytype Ts,
			       int normalize_q,
			       int verbose)
{
	if (!solver || !solver->work) {
		PX4_ERR("Error in tiny_set_attitude_dynamics: solver/work is nullptr");
		return 1;
	}

	if (solver->work->nx != TINY_NX || solver->work->nu != TINY_NU) {
		PX4_ERR("tiny_set_attitude_dynamics expects nx=%d and nu=%d", TINY_NX, TINY_NU);
		return 1;
	}

	if (Ts <= static_cast<tinytype>(0.0f)) {
		PX4_ERR("Sampling time Ts must be positive");
		return 1;
	}

	if (normalize_q) {
		const int status = normalize_quaternion(qw, qx, qy, qz);

		if (status != 0) {
			return status;
		}
	}

	const tiny_MatrixNxNx Adyn = computeAd(wx, wy, wz, Ts);
	const tiny_MatrixNxNu Bdyn = computeBd(qw, qx, qy, qz, Ts);
	return tiny_set_dynamics_matrices(solver, Adyn, Bdyn, verbose);
}

void tiny_initialize_sensitivity_matrices(TinySolver *solver)
{
	solver->cache->dKinf_drho.setZero();
	solver->cache->dPinf_drho.setZero();
	solver->cache->dC1_drho.setZero();
	solver->cache->dC2_drho.setZero();
}

#ifdef __cplusplus
}
#endif
