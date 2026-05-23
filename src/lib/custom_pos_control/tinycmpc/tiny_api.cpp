/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#include "tiny_api.hpp"
#include "tiny_api_constants.hpp"

#include <stddef.h>
#include <px4_platform_common/log.h>

#ifndef TINYMPC_ENABLE_INFO_LOGS
#define TINYMPC_ENABLE_INFO_LOGS 0
#endif

#if TINYMPC_ENABLE_INFO_LOGS
#define TINYMPC_INFO_LOG PX4_INFO
#else
#define TINYMPC_INFO_LOG(...) do {} while (0)
#endif

static int check_dimension(const char *name, const char *item, int actual, int expected)
{
	if (actual != expected) {
		PX4_ERR("%s has %d %s. Expected %d.", name, actual, item, expected);
		return 1;
	}

	return 0;
}

#if TINYMPC_ENABLE_INFO_LOGS
template<typename MatrixT>
static void log_matrix(const char *name, const MatrixT &m)
{
	char buf[2048] {};
	m.write_string(buf, sizeof(buf));
	TINYMPC_INFO_LOG("%s = %s", name, buf);
}
#else
template<typename MatrixT>
static void log_matrix(const char *, const MatrixT &)
{
}
#endif

template<size_t SrcRows, size_t SrcCols, typename MatrixT>
static void copy_overlap(MatrixT &dst, const float (&src)[SrcRows][SrcCols], size_t dst_rows, size_t dst_cols)
{
	dst.setZero();

	const size_t rows = (dst_rows < SrcRows) ? dst_rows : SrcRows;
	const size_t cols = (dst_cols < SrcCols) ? dst_cols : SrcCols;

	for (size_t i = 0; i < rows; ++i) {
		for (size_t j = 0; j < cols; ++j) {
			dst(i, j) = static_cast<tinytype>(src[i][j]);
		}
	}
}

static void initialize_q_stage_from_uniform(TinyWorkspace *work)
{
	for (size_t col = 0; col < TINYMPC_HORIZON; ++col) {
		for (size_t row = 0; row < TINYMPC_NX; ++row) {
			work->Q_stage(row, col) = work->Q(row);
		}
	}

	work->q_stage_initialized = 1;
}

#ifdef __cplusplus
extern "C" {
#endif

int tiny_setup(TinySolver **solverp,
	       tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
	       tinytype rho, int nx, int nu, int N,
	       tiny_MatrixNxNh x_min, tiny_MatrixNxNh x_max, tiny_MatrixNuNhm1 u_min, tiny_MatrixNuNhm1 u_max,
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

	int status = 0;
	status |= check_dimension("State count (nx)", "value", nx, TINYMPC_NX);
	status |= check_dimension("Input count (nu)", "value", nu, TINYMPC_NU);
	status |= check_dimension("Horizon length (N)", "value", N, TINYMPC_HORIZON);

	if (status != 0) {
		return status;
	}

	// Initialize solution
	solution->iter = 0;
	solution->solved = 0;
	solution->x.setZero();
	solution->u.setZero();

	// Initialize settings
	tiny_set_default_settings(settings);

	// Initialize workspace
	work->nx = TINYMPC_NX;
	work->nu = TINYMPC_NU;
	work->N = TINYMPC_HORIZON;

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

	const tiny_MatrixNxNx Q1 = tiny_MatrixNxNx(Q + rho * matrix::eye<tinytype, TINYMPC_NX>());
	const tiny_MatrixNuNu R1 = tiny_MatrixNuNu(R + rho * matrix::eye<tinytype, TINYMPC_NU>());

	work->Q = Q1.diag();
	work->R = R1.diag();
	work->Adyn = Adyn;
	work->Bdyn = Bdyn;
	initialize_q_stage_from_uniform(work);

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

	// Initialize cache
	status = tiny_precompute_and_set_cache(cache, Adyn, Bdyn,
					       matrix::diag<tinytype, TINYMPC_NX>(work->Q),
					       matrix::diag<tinytype, TINYMPC_NU>(work->R),
					       nx, nu, rho, verbose);
	if (status != 0) {
		return status;
	}

	if (settings->adaptive_rho) {
		tiny_initialize_sensitivity_matrices(solver);
	}

	return 0;
}

int tiny_precompute_and_set_cache(TinyCache *cache,
				  tiny_MatrixNxNx Adyn, tiny_MatrixNxNu Bdyn, tiny_MatrixNxNx Q, tiny_MatrixNuNu R,
				  int nx, int nu, tinytype rho, int verbose)
{
	if (!cache) {
		PX4_ERR("Error in tiny_precompute_and_set_cache: cache is nullptr");
		return 1;
	}

	int status = 0;
	status |= check_dimension("State count (nx)", "value", nx, TINYMPC_NX);
	status |= check_dimension("Input count (nu)", "value", nu, TINYMPC_NU);

	if (status != 0) {
		return status;
	}

	const tiny_MatrixNxNx Q1 = tiny_MatrixNxNx(Q + rho * matrix::eye<tinytype, TINYMPC_NX>());
	const tiny_MatrixNuNu R1 = tiny_MatrixNuNu(R + rho * matrix::eye<tinytype, TINYMPC_NU>());

	if (verbose) {
		log_matrix("A", Adyn);
		log_matrix("B", Bdyn);
		log_matrix("Q", Q1);
		log_matrix("R", R1);
		TINYMPC_INFO_LOG("rho = %.6f", static_cast<double>(rho));
	}

	tiny_MatrixNuNx Ktp1;
	Ktp1.setZero();

	tiny_MatrixNxNx Ptp1 = rho * matrix::eye<tinytype, TINYMPC_NX>();
	tiny_MatrixNuNx Kinf;
	Kinf.setZero();
	tiny_MatrixNxNx Pinf;
	Pinf.setZero();

	for (int i = 0; i < 1000; ++i) {
		const tiny_MatrixNuNu Quu = tiny_MatrixNuNu(R1 + Bdyn.transpose() * Ptp1 * Bdyn);
		Kinf = Quu.I() * Bdyn.transpose() * Ptp1 * Adyn;
		Pinf = tiny_MatrixNxNx(Q1 + Adyn.transpose() * Ptp1 * (Adyn - Bdyn * Kinf));

		if ((Kinf - Ktp1).abs().max() < static_cast<tinytype>(1e-5)) {
			if (verbose) {
				TINYMPC_INFO_LOG("Kinf converged after %d iterations", i + 1);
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
		TINYMPC_INFO_LOG("Precomputation finished");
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

int tiny_solve(TinySolver *solver)
{
	return solve(solver);
}

int tiny_update_settings(TinySettings *settings, tinytype abs_pri_tol, tinytype abs_dua_tol,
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

int tiny_set_x_ref(TinySolver *solver, tiny_MatrixNxNh x_ref)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_x_ref: solver is nullptr");
		return 1;
	}

	solver->work->Xref = x_ref;
	return 0;
}

int tiny_set_u_ref(TinySolver *solver, tiny_MatrixNuNhm1 u_ref)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_u_ref: solver is nullptr");
		return 1;
	}

	solver->work->Uref = u_ref;
	return 0;
}

int tiny_set_state_weights_uniform(TinySolver *solver, tiny_VectorNx q_state_weights)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_state_weights_uniform: solver is nullptr");
		return 1;
	}

	solver->work->Q = q_state_weights;
	initialize_q_stage_from_uniform(solver->work);
	return 0;
}

int tiny_set_state_weights_horizon(TinySolver *solver, tiny_MatrixNxNh q_state_weights)
{
	if (!solver) {
		PX4_ERR("Error in tiny_set_state_weights_horizon: solver is nullptr");
		return 1;
	}

	solver->work->Q_stage = q_state_weights;
	solver->work->Q = tiny_VectorNx(q_state_weights.col(0));
	solver->work->q_stage_initialized = 1;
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

void tiny_initialize_sensitivity_matrices(TinySolver *solver)
{
	solver->cache->dKinf_drho.setZero();
	solver->cache->dPinf_drho.setZero();
	solver->cache->dC1_drho.setZero();
	solver->cache->dC2_drho.setZero();

	static const float dKinf_drho[4][12] = {
		{0.0001f, -0.0001f, -0.0025f, 0.0003f, 0.0007f, 0.0050f, 0.0001f, -0.0001f, -0.0008f, 0.0000f, 0.0001f, 0.0008f},
		{-0.0001f, -0.0000f, -0.0025f, -0.0001f, -0.0006f, -0.0050f, -0.0001f, 0.0000f, -0.0008f, -0.0000f, -0.0001f, -0.0008f},
		{0.0000f, 0.0000f, -0.0025f, 0.0001f, 0.0004f, 0.0050f, 0.0000f, 0.0000f, -0.0008f, 0.0000f, 0.0000f, 0.0008f},
		{-0.0000f, 0.0001f, -0.0025f, -0.0003f, -0.0004f, -0.0050f, -0.0000f, 0.0001f, -0.0008f, -0.0000f, -0.0000f, -0.0008f}
	};

	static const float dPinf_drho[12][12] = {
		{0.0494f, -0.0045f, -0.0000f, 0.0110f, 0.1300f, -0.0283f, 0.0280f, -0.0026f, -0.0000f, 0.0004f, 0.0070f, -0.0094f},
		{-0.0045f, 0.0491f, 0.0000f, -0.1320f, -0.0111f, 0.0114f, -0.0026f, 0.0279f, 0.0000f, -0.0076f, -0.0004f, 0.0038f},
		{-0.0000f, 0.0000f, 2.4450f, 0.0000f, -0.0000f, -0.0000f, -0.0000f, 0.0000f, 1.2593f, 0.0000f, 0.0000f, 0.0000f},
		{0.0110f, -0.1320f, 0.0000f, 0.3913f, 0.0592f, 0.3108f, 0.0080f, -0.0776f, 0.0000f, 0.0254f, 0.0068f, 0.0750f},
		{0.1300f, -0.0111f, -0.0000f, 0.0592f, 0.4420f, 0.7771f, 0.0797f, -0.0081f, -0.0000f, 0.0068f, 0.0350f, 0.1875f},
		{-0.0283f, 0.0114f, -0.0000f, 0.3108f, 0.7771f, 10.0441f, 0.0272f, -0.0109f, 0.0000f, 0.0655f, 0.1639f, 2.6362f},
		{0.0280f, -0.0026f, -0.0000f, 0.0080f, 0.0797f, 0.0272f, 0.0163f, -0.0016f, -0.0000f, 0.0005f, 0.0047f, 0.0032f},
		{-0.0026f, 0.0279f, 0.0000f, -0.0776f, -0.0081f, -0.0109f, -0.0016f, 0.0161f, 0.0000f, -0.0046f, -0.0005f, -0.0013f},
		{-0.0000f, 0.0000f, 1.2593f, 0.0000f, -0.0000f, 0.0000f, -0.0000f, 0.0000f, 0.9232f, 0.0000f, 0.0000f, 0.0000f},
		{0.0004f, -0.0076f, 0.0000f, 0.0254f, 0.0068f, 0.0655f, 0.0005f, -0.0046f, 0.0000f, 0.0022f, 0.0017f, 0.0244f},
		{0.0070f, -0.0004f, 0.0000f, 0.0068f, 0.0350f, 0.1639f, 0.0047f, -0.0005f, 0.0000f, 0.0017f, 0.0054f, 0.0610f},
		{-0.0094f, 0.0038f, 0.0000f, 0.0750f, 0.1875f, 2.6362f, 0.0032f, -0.0013f, 0.0000f, 0.0244f, 0.0610f, 0.9869f}
	};

	static const float dC1_drho[4][4] = {
		{-0.0000f, 0.0000f, -0.0000f, 0.0000f},
		{0.0000f, -0.0000f, 0.0000f, -0.0000f},
		{-0.0000f, 0.0000f, -0.0000f, 0.0000f},
		{0.0000f, -0.0000f, 0.0000f, -0.0000f}
	};

	static const float dC2_drho[12][12] = {
		{0.0000f, -0.0000f, 0.0000f, 0.0000f, 0.0000f, -0.0000f, 0.0000f, -0.0000f, 0.0000f, 0.0000f, 0.0000f, -0.0000f},
		{-0.0000f, 0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f, -0.0000f, 0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f},
		{-0.0000f, 0.0000f, 0.0001f, 0.0000f, -0.0000f, -0.0000f, -0.0000f, 0.0000f, 0.0000f, 0.0000f, -0.0000f, -0.0000f},
		{0.0000f, -0.0000f, -0.0000f, 0.0001f, 0.0000f, -0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f, 0.0000f, -0.0000f},
		{0.0000f, -0.0000f, -0.0000f, 0.0000f, 0.0001f, -0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f, 0.0000f, -0.0000f},
		{-0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f, 0.0001f, -0.0000f, 0.0000f, -0.0000f, 0.0000f, 0.0000f, 0.0000f},
		{0.0000f, -0.0000f, 0.0000f, 0.0000f, 0.0000f, -0.0000f, 0.0000f, -0.0000f, 0.0000f, 0.0000f, 0.0000f, -0.0000f},
		{-0.0000f, 0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f, -0.0000f, 0.0000f, 0.0000f, -0.0000f, -0.0000f, 0.0000f},
		{-0.0000f, 0.0000f, 0.0021f, 0.0000f, -0.0000f, -0.0000f, -0.0000f, 0.0000f, 0.0006f, 0.0000f, -0.0000f, -0.0000f},
		{0.0002f, -0.0027f, -0.0000f, 0.0068f, 0.0005f, -0.0005f, 0.0001f, -0.0015f, -0.0000f, 0.0004f, 0.0000f, -0.0001f},
		{0.0027f, -0.0002f, 0.0000f, 0.0005f, 0.0066f, -0.0011f, 0.0015f, -0.0001f, 0.0000f, 0.0000f, 0.0004f, -0.0002f},
		{-0.0001f, 0.0001f, 0.0000f, -0.0000f, 0.0000f, 0.0041f, -0.0000f, 0.0000f, 0.0000f, 0.0000f, 0.0000f, 0.0006f}
	};

	copy_overlap(solver->cache->dKinf_drho, dKinf_drho, TINYMPC_NU, TINYMPC_NX);
	copy_overlap(solver->cache->dPinf_drho, dPinf_drho, TINYMPC_NX, TINYMPC_NX);
	copy_overlap(solver->cache->dC1_drho, dC1_drho, TINYMPC_NU, TINYMPC_NU);
	copy_overlap(solver->cache->dC2_drho, dC2_drho, TINYMPC_NX, TINYMPC_NX);
}

#ifdef __cplusplus
}
#endif
