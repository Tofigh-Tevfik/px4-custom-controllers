/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#include "admm.hpp"
#include "rho_benchmark.hpp"

#include <px4_platform_common/log.h>

#define DEBUG_MODULE "TINYALG"

template<size_t M, size_t N>
static tinytype max_abs(const matrix::Matrix<tinytype, M, N> &m)
{
	return m.abs().max();
}

static tiny_VectorNx normalize_quaternion(const tiny_VectorNx &q_in)
{
	tiny_VectorNx q = q_in;
	const tinytype n = q.norm();

	if (n > static_cast<tinytype>(1e-12f)) {
		q /= n;

	} else {
		q(0) = static_cast<tinytype>(1.0f);
		q(1) = static_cast<tinytype>(0.0f);
		q(2) = static_cast<tinytype>(0.0f);
		q(3) = static_cast<tinytype>(0.0f);
	}

	return q;
}

extern "C" {

void backward_pass_grad(TinySolver *solver)
{
	for (int i = solver->work->N - 2; i >= 0; --i) {
		const tiny_VectorNx p_next(solver->work->p.col(i + 1));
		const tiny_VectorNu r_i(solver->work->r.col(i));
		const tiny_VectorNx q_i(solver->work->q.col(i));

		const tiny_VectorNu d_i = solver->cache->Quu_inv
					  * (solver->work->Bdyn.transpose() * p_next + r_i);
		const tiny_VectorNx p_i = q_i + solver->cache->AmBKt * p_next
					  - solver->cache->Kinf.transpose() * r_i;

		solver->work->d.col(i) = d_i;
		solver->work->p.col(i) = p_i;
	}
}

void forward_pass(TinySolver *solver)
{
	for (int i = 0; i < solver->work->N - 1; ++i) {
		const tiny_VectorNx x_i(solver->work->x.col(i));
		const tiny_VectorNu d_i(solver->work->d.col(i));

		const tiny_VectorNu u_i = -(solver->cache->Kinf * x_i) - d_i;
		const tiny_VectorNx x_next = solver->work->Adyn * x_i + solver->work->Bdyn * u_i;

		solver->work->u.col(i) = u_i;
		solver->work->x.col(i + 1) = x_next;
	}
}

void update_slack(TinySolver *solver)
{
	solver->work->znew = solver->work->u + solver->work->y;
	solver->work->vnew = solver->work->x + solver->work->g;

	if (solver->settings->en_input_bound) {
		solver->work->znew = matrix::constrain(solver->work->znew, solver->work->u_min, solver->work->u_max);
	}

	if (solver->settings->en_state_bound) {
		solver->work->vnew = matrix::constrain(solver->work->vnew, solver->work->x_min, solver->work->x_max);
	}
}

void update_dual(TinySolver *solver)
{
	solver->work->y = solver->work->y + solver->work->u - solver->work->znew;
	solver->work->g = solver->work->g + solver->work->x - solver->work->vnew;
}

void update_linear_cost(TinySolver *solver)
{
	for (int col = 0; col < TINY_NM1; ++col) {
		for (int row = 0; row < TINY_NU; ++row) {
			solver->work->r(row, col) = -solver->work->Uref(row, col) * solver->work->R(row);
		}
	}

	solver->work->r -= solver->cache->rho * (solver->work->znew - solver->work->y);

	for (int col = 0; col < TINY_N; ++col) {
		tiny_VectorNx q_ref = normalize_quaternion(tiny_VectorNx(solver->work->Xref.col(col)));
		const tiny_VectorNx q_i = normalize_quaternion(tiny_VectorNx(solver->work->x.col(col)));

		if (q_ref.dot(q_i) < static_cast<tinytype>(0.0f)) {
			q_ref *= static_cast<tinytype>(-1.0f);
		}

		for (int row = 0; row < TINY_NX; ++row) {
			solver->work->q(row, col) = -q_ref(row) * solver->work->Q(row);
		}
	}

	solver->work->q -= solver->cache->rho * (solver->work->vnew - solver->work->g);

	const int terminal = TINY_N - 1;
	tiny_VectorNx q_ref_terminal = normalize_quaternion(tiny_VectorNx(solver->work->Xref.col(terminal)));
	const tiny_VectorNx q_terminal = normalize_quaternion(tiny_VectorNx(solver->work->x.col(terminal)));

	if (q_ref_terminal.dot(q_terminal) < static_cast<tinytype>(0.0f)) {
		q_ref_terminal *= static_cast<tinytype>(-1.0f);
	}

	const tiny_VectorNx v_terminal(solver->work->vnew.col(terminal));
	const tiny_VectorNx g_terminal(solver->work->g.col(terminal));

	tiny_VectorNx p_terminal = -(solver->cache->Pinf * q_ref_terminal);
	p_terminal -= solver->cache->rho * (v_terminal - g_terminal);
	solver->work->p.col(terminal) = p_terminal;
}

bool termination_condition(TinySolver *solver)
{
	if (solver->work->iter % solver->settings->check_termination == 0) {
		solver->work->primal_residual_state = max_abs(solver->work->x - solver->work->vnew);
		solver->work->dual_residual_state = max_abs(solver->work->v - solver->work->vnew) * solver->cache->rho;
		solver->work->primal_residual_input = max_abs(solver->work->u - solver->work->znew);
		solver->work->dual_residual_input = max_abs(solver->work->z - solver->work->znew) * solver->cache->rho;

		if (solver->work->primal_residual_state < solver->settings->abs_pri_tol &&
		    solver->work->primal_residual_input < solver->settings->abs_pri_tol &&
		    solver->work->dual_residual_state < solver->settings->abs_dua_tol &&
		    solver->work->dual_residual_input < solver->settings->abs_dua_tol) {
			return true;
		}
	}

	return false;
}

int solve(TinySolver *solver)
{
	if (!solver || !solver->work || !solver->cache || !solver->settings || !solver->solution) {
		PX4_ERR("tiny_solve invalid solver pointers");
		return 1;
	}

	if (solver->work->N <= 1 || solver->work->N > TINY_N ||
	    solver->work->nx != TINY_NX || solver->work->nu != TINY_NU) {
		PX4_ERR("tiny_solve invalid dims nx=%d nu=%d N=%d (expected %d %d %d)",
			solver->work->nx, solver->work->nu, solver->work->N,
			TINY_NX, TINY_NU, TINY_N);
		return 1;
	}

	if (solver->settings->check_termination <= 0) {
		solver->settings->check_termination = 1;
	}

	if (solver->settings->max_iter <= 0) {
		solver->settings->max_iter = 1;
	}

	constexpr int k_fixed_max_iter = 20;
	if (solver->settings->max_iter > k_fixed_max_iter) {
		solver->settings->max_iter = k_fixed_max_iter;
	}

	// Warm start: reuse last solution as the initial iterate, but keep the current x0.
	const tiny_VectorNx x0 = solver->work->x.col(0);
	solver->work->x = solver->solution->x;
	solver->work->u = solver->solution->u;
	solver->work->v = solver->solution->x;
	solver->work->z = solver->solution->u;
	solver->work->x.col(0) = x0;
	solver->work->v.col(0) = x0;

	solver->solution->solved = 0;
	solver->solution->iter = 0;
	solver->work->status = 11;
	solver->work->iter = 0;

	RhoAdapter *adapter = nullptr;
	RhoBenchmarkResult *rho_result = nullptr;

	if (solver->settings->adaptive_rho) {
		static RhoAdapter *rho_adapter_storage{nullptr};
		static RhoBenchmarkResult *rho_result_storage{nullptr};

		if (!rho_adapter_storage) {
			rho_adapter_storage = new RhoAdapter();
		}

		if (!rho_result_storage) {
			rho_result_storage = new RhoBenchmarkResult();
		}

		if (!rho_adapter_storage || !rho_result_storage) {
			PX4_ERR("adaptive rho storage allocation failed");
			return 1;
		}

		adapter = rho_adapter_storage;
		rho_result = rho_result_storage;
		adapter->rho_min = solver->settings->adaptive_rho_min;
		adapter->rho_max = solver->settings->adaptive_rho_max;
		adapter->clip = solver->settings->adaptive_rho_enable_clipping;
	}

	for (int i = 0; i < solver->settings->max_iter; ++i) {
		forward_pass(solver);
		update_slack(solver);
		update_dual(solver);
		update_linear_cost(solver);
		solver->work->iter += 1;

		if (solver->settings->adaptive_rho) {
			if (i > 0 && i % 5 == 0) {
				benchmark_rho_adaptation(
					adapter,
					solver->work->x,
					solver->work->u,
					solver->work->vnew,
					solver->work->znew,
					solver->work->g,
					solver->work->y,
					solver->cache,
					solver->work,
					solver->work->N,
					rho_result);
			}
		}

		if (termination_condition(solver)) {
			solver->work->status = 1;
			solver->solution->iter = solver->work->iter;
			solver->solution->solved = 1;
			solver->solution->x = solver->work->vnew;
			solver->solution->u = solver->work->znew;
			return 0;
		}

		solver->work->v = solver->work->vnew;
		solver->work->z = solver->work->znew;

		backward_pass_grad(solver);
	}

	solver->solution->iter = solver->work->iter;
	solver->solution->solved = 0;
	solver->solution->x = solver->work->vnew;
	solver->solution->u = solver->work->znew;
	return 1;
}

} /* extern "C" */
