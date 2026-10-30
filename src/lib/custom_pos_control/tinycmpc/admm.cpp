#include "admm.hpp"
#include "../thrust_cone.hpp"
#include "rho_benchmark.hpp"
#include <px4_platform_common/log.h>

#define DEBUG_MODULE "TINYALG"

template<size_t M, size_t N>
static tinytype max_abs(const matrix::Matrix<tinytype, M, N> &m)
{
	return m.abs().max();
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

extern "C" {

void backward_pass_grad(TinySolver *solver)
{
	for (int i = solver->work->N - 2; i >= 0; --i) {
		const tiny_VectorNx p_next(solver->work->p.col(i + 1));
		const tiny_VectorNu r_i(solver->work->r.col(i));
		const tiny_VectorNx q_i(solver->work->q.col(i));

		const bool stage = solver->cache->use_stage_gains;
		const tiny_MatrixNuNu &Quu_inv = stage ? solver->cache->Quu_inv_stage[i] : solver->cache->Quu_inv;
		const tiny_MatrixNxNx &AmBKt = stage ? solver->cache->AmBKt_stage[i] : solver->cache->AmBKt;
		const tiny_MatrixNuNx &K = stage ? solver->cache->K_stage[i] : solver->cache->Kinf;

		const tiny_VectorNu d_i = Quu_inv * (solver->work->Bdyn.transpose() * p_next + r_i);
		const tiny_VectorNx p_i = q_i + AmBKt * p_next - K.transpose() * r_i;

		solver->work->d.col(i) = d_i;
		solver->work->p.col(i) = p_i;
	}
}

void forward_pass(TinySolver *solver)
{
	for (int i = 0; i < solver->work->N - 1; ++i) {
		const tiny_VectorNx x_i(solver->work->x.col(i));
		const tiny_VectorNu d_i(solver->work->d.col(i));

		const tiny_MatrixNuNx &K = solver->cache->use_stage_gains ? solver->cache->K_stage[i] : solver->cache->Kinf;
		const tiny_VectorNu u_i = -(K * x_i) - d_i;
		const tiny_VectorNx x_next = solver->work->Adyn * x_i + solver->work->Bdyn * u_i;

		solver->work->u.col(i) = u_i;
		solver->work->x.col(i + 1) = x_next;
	}
}

void update_slack(TinySolver *solver)
{
	solver->work->znew = solver->work->u + solver->work->y;
	solver->work->vnew = solver->work->x + solver->work->g;

	if (solver->settings->en_input_cone) {
		// z_k = Proj_C(u_k + y_k + a_off_k) - a_off_k (closed form, thrust_cone.hpp); the Riccati cache is unaffected
		thrust_cone::Limits lim;
		lim.mu = solver->work->cone_mu;
		lim.t_min = solver->work->cone_tmin;
		lim.f_max = solver->work->cone_fmax;
		constexpr float k_active_tol = 1e-4f; // [m/s^2] a projection that moves the point less is not counted
		int active_nodes = 0;
		solver->work->cone_active_node0 = 0;

		for (int k = 0; k < solver->work->N - 1; ++k) {
			float a[3];
			float p[3];

			for (int i = 0; i < 3; ++i) {
				a[i] = solver->work->znew(i, k) + solver->work->a_off(i, k);
			}

			if (thrust_cone::project(a, p, lim)) {
				const float d2 = (p[0] - a[0]) * (p[0] - a[0]) + (p[1] - a[1]) * (p[1] - a[1]) + (p[2] - a[2]) * (p[2] - a[2]);

				if (d2 > k_active_tol * k_active_tol) {
					active_nodes++;

					if (k == 0) {
						solver->work->cone_active_node0 = 1;
					}
				}

				for (int i = 0; i < 3; ++i) {
					solver->work->znew(i, k) = p[i] - solver->work->a_off(i, k);
				}
			}
		}

		solver->work->cone_active_nodes = active_nodes;

	} else if (solver->settings->en_input_bound) {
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
	ensure_q_stage_initialized(solver->work);

	for (size_t col = 0; col < TINYMPC_HORIZON_M1; ++col) {
		for (size_t row = 0; row < TINYMPC_NU; ++row) {
			solver->work->r(row, col) = -solver->work->Uref(row, col) * solver->work->R(row);
		}
	}

	solver->work->r -= solver->cache->rho * (solver->work->znew - solver->work->y);

	for (size_t col = 0; col < TINYMPC_HORIZON; ++col) {
		for (size_t row = 0; row < TINYMPC_NX; ++row) {
			solver->work->q(row, col) = -solver->work->Xref(row, col) * solver->work->Q_stage(row, col);
		}
	}

	solver->work->q -= solver->cache->rho * (solver->work->vnew - solver->work->g);

	const size_t terminal = TINYMPC_HORIZON - 1;
	const tiny_VectorNx xref_terminal(solver->work->Xref.col(terminal));
	const tiny_VectorNx v_terminal(solver->work->vnew.col(terminal));
	const tiny_VectorNx g_terminal(solver->work->g.col(terminal));

	tiny_VectorNx p_terminal = -(solver->cache->Pinf * xref_terminal);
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

	if (solver->work->N <= 1 || solver->work->N > static_cast<int>(TINYMPC_HORIZON) ||
	    solver->work->nx != static_cast<int>(TINYMPC_NX) ||
	    solver->work->nu != static_cast<int>(TINYMPC_NU)) {
		PX4_ERR("tiny_solve invalid dims nx=%d nu=%d N=%d (expected %d %d %d)",
			solver->work->nx, solver->work->nu, solver->work->N,
			TINYMPC_NX, TINYMPC_NU, TINYMPC_HORIZON);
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

	ensure_q_stage_initialized(solver->work);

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
		// Allocate this large storage only when adaptive rho is actually enabled.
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

	tiny_MatrixNxNh v_prev = solver->work->vnew;
	tiny_MatrixNuNhm1 z_prev = solver->work->znew;

	for (int i = 0; i < solver->settings->max_iter; ++i) {
		forward_pass(solver);
		update_slack(solver);
		update_dual(solver);
		update_linear_cost(solver);
		solver->work->iter += 1;

		if (solver->settings->adaptive_rho) {
			const tinytype pri_res_input = max_abs(solver->work->u - solver->work->znew);
			const tinytype pri_res_state = max_abs(solver->work->x - solver->work->vnew);
			const tinytype dua_res_input = solver->cache->rho * max_abs(solver->work->znew - z_prev);
			const tinytype dua_res_state = solver->cache->rho * max_abs(solver->work->vnew - v_prev);
			(void)pri_res_input;
			(void)pri_res_state;
			(void)dua_res_input;
			(void)dua_res_state;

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

		z_prev = solver->work->znew;
		v_prev = solver->work->vnew;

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
