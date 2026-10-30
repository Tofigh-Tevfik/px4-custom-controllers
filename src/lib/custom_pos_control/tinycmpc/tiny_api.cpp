#include "tiny_api.hpp"
#include "tiny_api_constants.hpp"

#include <math.h>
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
	cache->Kinf_nom = Kinf;
	cache->Pinf_nom = Pinf;
	cache->Quu_inv_nom = Quu_inv;
	cache->AmBKt_nom = AmBKt;
	cache->full_riccati_active = 0;
	cache->full_riccati_iters = 0;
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
	settings->en_input_cone = 0;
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

int tiny_update_stage_riccati(TinySolver *solver)
{
	// Finite-horizon Riccati pass with the stage weights Q_stage (diagonal), R and rho, terminal P_{N-1} = Pinf.
	// The double integrator decouples into one (position, velocity) pair per axis, so the pass runs on 2x2 matrices:
	//   K_k = (R1 + b'P b)^-1 b'P A,  P_k = Q1_k + A'P (A - b K_k),  P = P_{k+1},  Q1_k = Q_stage(:, k) + rho, R1 = R + rho.
	// This is not the infinite-horizon recompute of applyCostWeights(): one backward sweep of N-1 steps per solve.
	if (!solver || !solver->work || !solver->cache) {
		return 1;
	}

	TinyWorkspace *work = solver->work;
	TinyCache *cache = solver->cache;
	const tinytype rho = cache->rho;
	const tinytype dt = work->Adyn(0, 3);
	const tinytype b0 = work->Bdyn(0, 0);
	const tinytype b1 = work->Bdyn(3, 0);
	constexpr int naxes = TINYMPC_NU;

	for (int k = 0; k < TINYMPC_HORIZON_M1; ++k) {
		cache->K_stage[k].setZero();
		cache->Quu_inv_stage[k].setZero();
		cache->AmBKt_stage[k].setZero();
	}

	for (int ax = 0; ax < naxes; ++ax) {
		const int ip = ax;
		const int iv = ax + naxes;
		tinytype P00 = cache->Pinf(ip, ip);
		tinytype P01 = static_cast<tinytype>(0.5f) * (cache->Pinf(ip, iv) + cache->Pinf(iv, ip));
		tinytype P11 = cache->Pinf(iv, iv);
		const tinytype R1 = work->R(ax) + rho;

		for (int k = TINYMPC_HORIZON_M1 - 1; k >= 0; --k) {
			const tinytype Pb0 = P00 * b0 + P01 * b1;
			const tinytype Pb1 = P01 * b0 + P11 * b1;
			const tinytype inv = static_cast<tinytype>(1.f) / (R1 + b0 * Pb0 + b1 * Pb1);
			const tinytype K0 = inv * Pb0;
			const tinytype K1 = inv * (Pb0 * dt + Pb1);

			// A - b K
			const tinytype M00 = static_cast<tinytype>(1.f) - b0 * K0;
			const tinytype M01 = dt - b0 * K1;
			const tinytype M10 = -b1 * K0;
			const tinytype M11 = static_cast<tinytype>(1.f) - b1 * K1;

			cache->K_stage[k](ax, ip) = K0;
			cache->K_stage[k](ax, iv) = K1;
			cache->Quu_inv_stage[k](ax, ax) = inv;
			cache->AmBKt_stage[k](ip, ip) = M00;
			cache->AmBKt_stage[k](ip, iv) = M10;
			cache->AmBKt_stage[k](iv, ip) = M01;
			cache->AmBKt_stage[k](iv, iv) = M11;

			// P_k = Q1_k + A' P M, A' = [1 0; dt 1]
			const tinytype PM00 = P00 * M00 + P01 * M10;
			const tinytype PM01 = P00 * M01 + P01 * M11;
			const tinytype PM10 = P01 * M00 + P11 * M10;
			const tinytype PM11 = P01 * M01 + P11 * M11;
			const tinytype n00 = work->Q_stage(ip, k) + rho + PM00;
			const tinytype n01 = PM01;
			const tinytype n10 = dt * PM00 + PM10;
			const tinytype n11 = work->Q_stage(iv, k) + rho + dt * PM01 + PM11;
			P00 = n00;
			P01 = static_cast<tinytype>(0.5f) * (n01 + n10);
			P11 = n11;
		}
	}

	cache->use_stage_gains = 1;
	return 0;
}

int tiny_update_terminal_riccati(TinySolver *solver, int full)
{
	// Infinite-horizon Riccati recursion of tiny_precompute_and_set_cache, per axis: the double integrator decouples
	// into one (position, velocity) pair per axis with diagonal weights, so each axis is a 2x2 problem
	//   K = (R1 + b'P b)^-1 b'P A,  P <- Q1 + A'P (A - b K),  from P = rho I,  Q1 = mean_k Q_stage(:, k) + rho,  R1 = R + rho,
	// iterated for all axes together until max |K - K_prev| < 1e-5 (at most 1000 times), as the 6x6 version does.
	// The weight is the mean over the horizon: CMPC's convolution kernel is zero at both ends, so its first and last
	// nodes always get the minimum weight and a terminal-node weight would never follow the profile.
	if (!solver || !solver->work || !solver->cache) {
		return 1;
	}

	TinyCache *cache = solver->cache;

	if (full) {
		TinyWorkspace *work = solver->work;
		const tinytype rho = cache->rho;
		const tinytype dt = work->Adyn(0, 3);
		const tinytype b0 = work->Bdyn(0, 0);
		const tinytype b1 = work->Bdyn(3, 0);
		constexpr int naxes = TINYMPC_NU;

		tinytype P00[naxes], P01[naxes], P11[naxes]; // P_{t+1}
		tinytype K0[naxes], K1[naxes];               // K_{t+1}
		tinytype N00[naxes], N01[naxes], N11[naxes]; // P_t
		tinytype Q0[naxes], Q1[naxes], R1[naxes];

		for (int ax = 0; ax < naxes; ++ax) {
			P00[ax] = rho; P01[ax] = 0; P11[ax] = rho;
			K0[ax] = 0; K1[ax] = 0;
			N00[ax] = rho; N01[ax] = 0; N11[ax] = rho;
			tinytype qp = 0;
			tinytype qv = 0;

			for (int k = 0; k < TINYMPC_HORIZON; ++k) {
				qp += work->Q_stage(ax, k);
				qv += work->Q_stage(ax + naxes, k);
			}

			Q0[ax] = qp / TINYMPC_HORIZON + rho;
			Q1[ax] = qv / TINYMPC_HORIZON + rho;
			R1[ax] = work->R(ax) + rho;
		}

		int iters = 0;

		for (int i = 0; i < 1000; ++i) {
			iters = i + 1;
			tinytype dk = 0;

			for (int ax = 0; ax < naxes; ++ax) {
				const tinytype Pb0 = P00[ax] * b0 + P01[ax] * b1;
				const tinytype Pb1 = P01[ax] * b0 + P11[ax] * b1;
				const tinytype inv = static_cast<tinytype>(1.f) / (R1[ax] + b0 * Pb0 + b1 * Pb1);
				const tinytype k0 = inv * Pb0;
				const tinytype k1 = inv * (Pb0 * dt + Pb1);
				const tinytype M00 = static_cast<tinytype>(1.f) - b0 * k0;
				const tinytype M01 = dt - b0 * k1;
				const tinytype M10 = -b1 * k0;
				const tinytype M11 = static_cast<tinytype>(1.f) - b1 * k1;
				const tinytype PM00 = P00[ax] * M00 + P01[ax] * M10;
				const tinytype PM01 = P00[ax] * M01 + P01[ax] * M11;
				const tinytype PM10 = P01[ax] * M00 + P11[ax] * M10;
				const tinytype PM11 = P01[ax] * M01 + P11[ax] * M11;
				N00[ax] = Q0[ax] + PM00;
				N01[ax] = static_cast<tinytype>(0.5f) * (PM01 + dt * PM00 + PM10);
				N11[ax] = Q1[ax] + dt * PM01 + PM11;
				dk = fmaxf(dk, fmaxf(fabsf(k0 - K0[ax]), fabsf(k1 - K1[ax])));
				K0[ax] = k0;
				K1[ax] = k1;
			}

			if (dk < static_cast<tinytype>(1e-5)) {
				break;
			}

			for (int ax = 0; ax < naxes; ++ax) {
				P00[ax] = N00[ax]; P01[ax] = N01[ax]; P11[ax] = N11[ax];
			}
		}

		// Kinf from P_{t+1}, Pinf = P_t, Quu_inv and AmBKt from Pinf and Kinf (as in tiny_precompute_and_set_cache)
		cache->Kinf.setZero();
		cache->Pinf.setZero();
		cache->Quu_inv.setZero();
		cache->AmBKt.setZero();

		for (int ax = 0; ax < naxes; ++ax) {
			const int ip = ax;
			const int iv = ax + naxes;
			cache->Kinf(ax, ip) = K0[ax];
			cache->Kinf(ax, iv) = K1[ax];
			cache->Pinf(ip, ip) = N00[ax];
			cache->Pinf(ip, iv) = N01[ax];
			cache->Pinf(iv, ip) = N01[ax];
			cache->Pinf(iv, iv) = N11[ax];
			const tinytype Pb0 = N00[ax] * b0 + N01[ax] * b1;
			const tinytype Pb1 = N01[ax] * b0 + N11[ax] * b1;
			cache->Quu_inv(ax, ax) = static_cast<tinytype>(1.f) / (R1[ax] + b0 * Pb0 + b1 * Pb1);
			cache->AmBKt(ip, ip) = static_cast<tinytype>(1.f) - b0 * K0[ax];
			cache->AmBKt(ip, iv) = -b1 * K0[ax];
			cache->AmBKt(iv, ip) = dt - b0 * K1[ax];
			cache->AmBKt(iv, iv) = static_cast<tinytype>(1.f) - b1 * K1[ax];
		}

		cache->C1 = cache->Quu_inv;
		cache->C2 = cache->AmBKt;
		cache->full_riccati_active = 1;
		cache->full_riccati_iters = iters;
		return 0;
	}

	if (cache->full_riccati_active) {
		cache->Kinf = cache->Kinf_nom;
		cache->Pinf = cache->Pinf_nom;
		cache->Quu_inv = cache->Quu_inv_nom;
		cache->AmBKt = cache->AmBKt_nom;
		cache->C1 = cache->Quu_inv;
		cache->C2 = cache->AmBKt;
		cache->full_riccati_active = 0;
	}

	cache->full_riccati_iters = 0;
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
