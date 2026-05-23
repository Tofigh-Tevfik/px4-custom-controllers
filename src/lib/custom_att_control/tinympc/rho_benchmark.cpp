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
	const tiny_MatrixNxN &x_prev,
	const tiny_MatrixNuNm1 &u_prev,
	const tiny_MatrixNxN &v_prev,
	const tiny_MatrixNuNm1 &z_prev,
	const tiny_MatrixNxN &g_prev,
	const tiny_MatrixNuNm1 &y_prev,
	TinyCache *cache,
	TinyWorkspace *work,
	int N)
{
	if (!adapter->matrices_initialized) {
		initialize_format_matrices(adapter, TINY_NX, TINY_NU, N);
	}

	int x_idx = 0;
	for (int i = 0; i < N; ++i) {
		for (int r = 0; r < TINY_NX; ++r) {
			adapter->x_decision(x_idx + r) = x_prev(r, i);
		}

		x_idx += TINY_NX;

		if (i < N - 1) {
			for (int r = 0; r < TINY_NU; ++r) {
				adapter->x_decision(x_idx + r) = u_prev(r, i);
			}

			x_idx += TINY_NU;
		}
	}

	adapter->A_matrix.setZero();

	for (int i = 0; i < N - 1; ++i) {
		int row_start = i * TINY_NU;
		int col_start = i * (TINY_NX + TINY_NU) + TINY_NX;

		for (int r = 0; r < TINY_NU; ++r) {
			adapter->A_matrix(row_start + r, col_start + r) = 1.0;
		}

		row_start = (N - 1) * TINY_NU + i * TINY_NX;
		col_start = i * (TINY_NX + TINY_NU);

		for (int r = 0; r < TINY_NX; ++r) {
			for (int c = 0; c < TINY_NX; ++c) {
				adapter->A_matrix(row_start + r, col_start + c) = work->Adyn(r, c);
			}

			for (int c = 0; c < TINY_NU; ++c) {
				adapter->A_matrix(row_start + r, col_start + TINY_NX + c) = work->Bdyn(r, c);
			}
		}

		const int next_state_idx = col_start + TINY_NX + TINY_NU;

		if (next_state_idx + TINY_NX <= TINY_DECISION_DIM) {
			for (int r = 0; r < TINY_NX; ++r) {
				adapter->A_matrix(row_start + r, next_state_idx + r) = -1.0;
			}
		}
	}

	for (int i = 0; i < N - 1; ++i) {
		for (int r = 0; r < TINY_NU; ++r) {
			adapter->z_vector(i * TINY_NU + r) = z_prev(r, i);
			adapter->y_vector(i * TINY_NU + r) = y_prev(r, i);
		}

		for (int r = 0; r < TINY_NX; ++r) {
			const int idx = (N - 1) * TINY_NU + i * TINY_NX + r;
			adapter->z_vector(idx) = v_prev(r, i + 1);
			adapter->y_vector(idx) = g_prev(r, i + 1);
		}
	}

	adapter->P_matrix.setZero();
	x_idx = 0;

	for (int i = 0; i < N; ++i) {
		if (i == N - 1) {
			for (int r = 0; r < TINY_NX; ++r) {
				for (int c = 0; c < TINY_NX; ++c) {
					adapter->P_matrix(x_idx + r, x_idx + c) = cache->Pinf(r, c);
				}
			}
		} else {
			for (int r = 0; r < TINY_NX; ++r) {
				adapter->P_matrix(x_idx + r, x_idx + r) = work->Q(r);
			}
		}

		x_idx += TINY_NX;

		if (i < N - 1) {
			for (int r = 0; r < TINY_NU; ++r) {
				adapter->P_matrix(x_idx + r, x_idx + r) = work->R(r);
			}

			x_idx += TINY_NU;
		}
	}

	x_idx = 0;
	for (int i = 0; i < N; ++i) {
		for (int r = 0; r < TINY_NX; ++r) {
			adapter->q_vector(x_idx + r) = work->Q(r) * x_prev(r, i);
		}

		x_idx += TINY_NX;

		if (i < N - 1) {
			for (int r = 0; r < TINY_NU; ++r) {
				adapter->q_vector(x_idx + r) = work->R(r) * u_prev(r, i);
			}

			x_idx += TINY_NU;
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
	const tinytype eps = static_cast<tinytype>(1e-10f);
	const tinytype normalized_pri = pri_res / (pri_norm + eps);
	const tinytype normalized_dual = dual_res / (dual_norm + eps);
	const tinytype ratio = normalized_pri / (normalized_dual + eps);

	tinytype new_rho = current_rho * static_cast<tinytype>(sqrt(static_cast<double>(ratio)));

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
	const tiny_MatrixNxN &x_prev,
	const tiny_MatrixNuNm1 &u_prev,
	const tiny_MatrixNxN &v_prev,
	const tiny_MatrixNuNm1 &z_prev,
	const tiny_MatrixNxN &g_prev,
	const tiny_MatrixNuNm1 &y_prev,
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
