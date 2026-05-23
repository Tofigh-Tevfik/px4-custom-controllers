/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#include "rho_benchmark.hpp"

#include <math.h>

#ifdef ARDUINO
#include <Arduino.h>
#else
uint32_t micros()
{
	return 0;
}
#endif

template<size_t M, size_t N>
static tinytype max_abs(const matrix::Matrix<tinytype, M, N> &m)
{
	return m.abs().max();
}

template<size_t M>
static tinytype max_abs(const matrix::Vector<tinytype, M> &v)
{
	return v.abs().max();
}

static tinytype max_value(tinytype a, tinytype b)
{
	return (a > b) ? a : b;
}

static tinytype min_value(tinytype a, tinytype b)
{
	return (a < b) ? a : b;
}

static void ensure_q_stage_initialized(TinyWorkspace *work)
{
	if (work->q_stage_initialized) {
		return;
	}

	for (size_t col = 0; col < TINYMPC_HORIZON; ++col) {
		for (size_t row = 0; row < TINYMPC_NX; ++row) {
			work->Q_stage(row, col) = work->Q(row);
		}
	}

	work->q_stage_initialized = 1;
}

void initialize_format_matrices(RhoAdapter *adapter, int nx, int nu, int N)
{
	adapter->A_matrix.setZero();
	adapter->z_vector.setZero();
	adapter->y_vector.setZero();
	adapter->x_decision.setZero();
	adapter->P_matrix.setZero();
	adapter->q_vector.setZero();
	adapter->Ax_vector.setZero();
	adapter->r_prim_vector.setZero();
	adapter->r_dual_vector.setZero();
	adapter->Px_vector.setZero();
	adapter->ATy_vector.setZero();
	adapter->format_nx = nx;
	adapter->format_nu = nu;
	adapter->format_N = N;
	adapter->matrices_initialized = true;
}

void format_matrices(
	RhoAdapter *adapter,
	const tiny_MatrixNxNh &x_prev,
	const tiny_MatrixNuNhm1 &u_prev,
	const tiny_MatrixNxNh &v_prev,
	const tiny_MatrixNuNhm1 &z_prev,
	const tiny_MatrixNxNh &g_prev,
	const tiny_MatrixNuNhm1 &y_prev,
	TinyCache *cache,
	TinyWorkspace *work,
	int N)
{
	ensure_q_stage_initialized(work);

	if (!adapter->matrices_initialized) {
		initialize_format_matrices(adapter, TINYMPC_NX, TINYMPC_NU, N);
	}

	int x_idx = 0;
	for (int i = 0; i < N; ++i) {
		for (size_t r = 0; r < TINYMPC_NX; ++r) {
			adapter->x_decision(x_idx + static_cast<int>(r)) = x_prev(r, i);
		}

		x_idx += TINYMPC_NX;

		if (i < N - 1) {
			for (size_t r = 0; r < TINYMPC_NU; ++r) {
				adapter->x_decision(x_idx + static_cast<int>(r)) = u_prev(r, i);
			}

			x_idx += TINYMPC_NU;
		}
	}

	adapter->A_matrix.setZero();

	for (int i = 0; i < N - 1; ++i) {
		int row_start = i * TINYMPC_NU;
		int col_start = i * (TINYMPC_NX + TINYMPC_NU) + TINYMPC_NX;

		for (size_t r = 0; r < TINYMPC_NU; ++r) {
			adapter->A_matrix(row_start + static_cast<int>(r), col_start + static_cast<int>(r)) = 1.0;
		}

		row_start = (N - 1) * TINYMPC_NU + i * TINYMPC_NX;
		col_start = i * (TINYMPC_NX + TINYMPC_NU);

		for (size_t r = 0; r < TINYMPC_NX; ++r) {
			for (size_t c = 0; c < TINYMPC_NX; ++c) {
				adapter->A_matrix(row_start + static_cast<int>(r), col_start + static_cast<int>(c)) = work->Adyn(r, c);
			}

			for (size_t c = 0; c < TINYMPC_NU; ++c) {
				adapter->A_matrix(row_start + static_cast<int>(r), col_start + TINYMPC_NX + static_cast<int>(c)) = work->Bdyn(r, c);
			}
		}

		const int next_state_idx = col_start + TINYMPC_NX + TINYMPC_NU;

		if (next_state_idx + TINYMPC_NX <= TINYMPC_X_DECISION_SIZE) {
			for (size_t r = 0; r < TINYMPC_NX; ++r) {
				adapter->A_matrix(row_start + static_cast<int>(r), next_state_idx + static_cast<int>(r)) = -1.0;
			}
		}
	}

	for (int i = 0; i < N - 1; ++i) {
		for (size_t r = 0; r < TINYMPC_NU; ++r) {
			adapter->z_vector(i * TINYMPC_NU + static_cast<int>(r)) = z_prev(r, i);
			adapter->y_vector(i * TINYMPC_NU + static_cast<int>(r)) = y_prev(r, i);
		}

		for (size_t r = 0; r < TINYMPC_NX; ++r) {
			const int idx = (N - 1) * TINYMPC_NU + i * TINYMPC_NX + static_cast<int>(r);
			adapter->z_vector(idx) = v_prev(r, i + 1);
			adapter->y_vector(idx) = g_prev(r, i + 1);
		}
	}

	adapter->P_matrix.setZero();
	x_idx = 0;

	for (int i = 0; i < N; ++i) {
		if (i == N - 1) {
			for (size_t r = 0; r < TINYMPC_NX; ++r) {
				for (size_t c = 0; c < TINYMPC_NX; ++c) {
					adapter->P_matrix(x_idx + static_cast<int>(r), x_idx + static_cast<int>(c)) = cache->Pinf(r, c);
				}
			}
		} else {
			for (size_t r = 0; r < TINYMPC_NX; ++r) {
				adapter->P_matrix(x_idx + static_cast<int>(r), x_idx + static_cast<int>(r)) = work->Q_stage(r, i);
			}
		}

		x_idx += TINYMPC_NX;

		if (i < N - 1) {
			for (size_t r = 0; r < TINYMPC_NU; ++r) {
				adapter->P_matrix(x_idx + static_cast<int>(r), x_idx + static_cast<int>(r)) = work->R(r);
			}

			x_idx += TINYMPC_NU;
		}
	}

	x_idx = 0;
	for (int i = 0; i < N; ++i) {
		for (size_t r = 0; r < TINYMPC_NX; ++r) {
			adapter->q_vector(x_idx + static_cast<int>(r)) = work->Q_stage(r, i) * x_prev(r, i);
		}

		x_idx += TINYMPC_NX;

		if (i < N - 1) {
			for (size_t r = 0; r < TINYMPC_NU; ++r) {
				adapter->q_vector(x_idx + static_cast<int>(r)) = work->R(r) * u_prev(r, i);
			}

			x_idx += TINYMPC_NU;
		}
	}
}

void compute_residuals(
	RhoAdapter *adapter,
	tinytype *pri_res,
	tinytype *dual_res,
	tinytype *pri_norm,
	tinytype *dual_norm)
{
	adapter->Ax_vector = adapter->A_matrix * adapter->x_decision;
	adapter->r_prim_vector = adapter->Ax_vector - adapter->z_vector;
	*pri_res = max_abs(adapter->r_prim_vector);
	*pri_norm = max_value(max_abs(adapter->Ax_vector), max_abs(adapter->z_vector));

	adapter->Px_vector = adapter->P_matrix * adapter->x_decision;
	adapter->ATy_vector = adapter->A_matrix.transpose() * adapter->y_vector;
	adapter->r_dual_vector = adapter->Px_vector + adapter->q_vector + adapter->ATy_vector;
	*dual_res = max_abs(adapter->r_dual_vector);

	*dual_norm = max_value(max_value(max_abs(adapter->Px_vector), max_abs(adapter->ATy_vector)),
			       max_abs(adapter->q_vector));
}

tinytype predict_rho(
	RhoAdapter *adapter,
	tinytype pri_res,
	tinytype dual_res,
	tinytype pri_norm,
	tinytype dual_norm,
	tinytype current_rho)
{
	const tinytype eps = 1e-10;
	const tinytype normalized_pri = pri_res / (pri_norm + eps);
	const tinytype normalized_dual = dual_res / (dual_norm + eps);
	const tinytype ratio = normalized_pri / (normalized_dual + eps);

	tinytype new_rho = current_rho * static_cast<tinytype>(sqrtf(static_cast<float>(ratio)));

	if (adapter->clip) {
		new_rho = min_value(max_value(new_rho, adapter->rho_min), adapter->rho_max);
	}

	return new_rho;
}

void update_matrices_with_derivatives(TinyCache *cache, tinytype new_rho)
{
	const tinytype delta_rho = new_rho - cache->rho;

	cache->Kinf = cache->Kinf + delta_rho * cache->dKinf_drho;
	cache->Pinf = cache->Pinf + delta_rho * cache->dPinf_drho;
	cache->C1 = cache->C1 + delta_rho * cache->dC1_drho;
	cache->C2 = cache->C2 + delta_rho * cache->dC2_drho;
	cache->rho = new_rho;
}

void benchmark_rho_adaptation(
	RhoAdapter *adapter,
	const tiny_MatrixNxNh &x_prev,
	const tiny_MatrixNuNhm1 &u_prev,
	const tiny_MatrixNxNh &v_prev,
	const tiny_MatrixNuNhm1 &z_prev,
	const tiny_MatrixNxNh &g_prev,
	const tiny_MatrixNuNhm1 &y_prev,
	TinyCache *cache,
	TinyWorkspace *work,
	int N,
	RhoBenchmarkResult *result)
{
	const uint32_t start_time = micros();

	format_matrices(adapter, x_prev, u_prev, v_prev, z_prev, g_prev, y_prev, cache, work, N);

	tinytype pri_res = 0;
	tinytype dual_res = 0;
	tinytype pri_norm = 0;
	tinytype dual_norm = 0;
	compute_residuals(adapter, &pri_res, &dual_res, &pri_norm, &dual_norm);

	const tinytype initial_rho = cache->rho;
	const tinytype new_rho = predict_rho(adapter, pri_res, dual_res, pri_norm, dual_norm, initial_rho);
	update_matrices_with_derivatives(cache, new_rho);

	result->time_us = micros() - start_time;
	result->initial_rho = initial_rho;
	result->final_rho = new_rho;
	result->pri_res = pri_res;
	result->dual_res = dual_res;
	result->pri_norm = pri_norm;
	result->dual_norm = dual_norm;
}
