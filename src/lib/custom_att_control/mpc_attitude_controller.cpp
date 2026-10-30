#include "mpc_attitude_controller.hpp"

#include <lib/mathlib/mathlib.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>

#include <tinympc/tiny_api.hpp>
#include <tinympc/tiny_data.hpp>

namespace
{
constexpr float k_default_dt_s = 0.01f;
constexpr float k_min_dt_s = 0.001f;
constexpr float k_max_dt_s = 0.05f;
constexpr float k_min_quat_norm = 1e-6f;
constexpr int k_solver_max_iter = 20;
constexpr int k_verbose_off = 0;
constexpr float k_attitude_deadband_rad = 0.02f;
constexpr float k_rate_deadband_rad_s = 0.05f;
constexpr float k_yaw_rate_deadband_rad_s = 0.02f;
constexpr float k_default_q_weights[3] = {3500.f, 3500.f, 30.f};

bool finiteQuaternion(const float q[4])
{
	return PX4_ISFINITE(q[0]) && PX4_ISFINITE(q[1]) && PX4_ISFINITE(q[2]) && PX4_ISFINITE(q[3]);
}

matrix::Quatf normalizedQuaternion(const float q_raw[4])
{
	matrix::Quatf q;

	if (!finiteQuaternion(q_raw)) {
		return q;
	}

	q = matrix::Quatf(q_raw);
	const float norm_q = q.norm();

	if (!PX4_ISFINITE(norm_q) || norm_q < k_min_quat_norm) {
		return matrix::Quatf();
	}

	q /= norm_q;
	return q;
}

bool finiteVector3(const matrix::Vector3f &v)
{
	return PX4_ISFINITE(v(0)) && PX4_ISFINITE(v(1)) && PX4_ISFINITE(v(2));
}

matrix::Quatf applyYawWeight(const matrix::Quatf &q_current, const matrix::Quatf &q_des, float yaw_weight)
{
	const float yaw_w = math::constrain(yaw_weight, 0.f, 1.f);

	matrix::Quatf qd = q_des;

	const matrix::Vector3f e_z = q_current.dcm_z();
	const matrix::Vector3f e_z_d = qd.dcm_z();
	matrix::Quatf qd_red(e_z, e_z_d);

	if (fabsf(qd_red(1)) > (1.f - 1e-5f) || fabsf(qd_red(2)) > (1.f - 1e-5f)) {
		qd_red = qd;

	} else {
		qd_red *= q_current;
	}

	matrix::Quatf qd_dyaw = qd_red.inversed() * qd;
	qd_dyaw.canonicalize();
	qd_dyaw(0) = math::constrain(qd_dyaw(0), -1.f, 1.f);
	qd_dyaw(3) = math::constrain(qd_dyaw(3), -1.f, 1.f);

	matrix::Quatf qd_yaw(cosf(yaw_w * acosf(qd_dyaw(0))), 0.f, 0.f, sinf(yaw_w * asinf(qd_dyaw(3))));
	return qd_red * qd_yaw;
}

inline float sanitize_weight(const float value, const float fallback)
{
	return (PX4_ISFINITE(value) && value >= 0.f) ? value : fallback;
}

} // namespace

MPCAttitudeController::MPCAttitudeController(ModuleParams *parent) :
	ModuleParams(parent)
{
	parametersUpdate();

	const hrt_abstime now = hrt_absolute_time();
	_last_run_time = now;
	_last_linearization_time = now;
}

bool MPCAttitudeController::ensureSolverInitialized()
{
	if (_solver_initialized) {
		return true;
	}

	if (_solver_init_attempted) {
		return false;
	}

	_solver_init_attempted = true;
	_solver_initialized = (tiny_initialize_runtime_defaults() == 0);

	if (!_solver_initialized) {
		PX4_ERR("TinyMPC runtime initialization failed");
	} else {
		applyCostWeights();
	}

	return _solver_initialized;
}

void MPCAttitudeController::applyCostWeights()
{
	if (!_weights_dirty || !_solver_initialized) {
		return;
	}

	if (!tiny_solver.work || !tiny_solver.cache) {
		return;
	}

	tiny_solver.work->Q.setZero();
	tiny_solver.work->Q(0) = static_cast<tinytype>(0.f);
	tiny_solver.work->Q(1) = static_cast<tinytype>(_q_weight_x);
	tiny_solver.work->Q(2) = static_cast<tinytype>(_q_weight_y);
	tiny_solver.work->Q(3) = static_cast<tinytype>(_q_weight_z);

	const tiny_MatrixNxNx Q = matrix::diag<tinytype, TINY_NX>(tiny_solver.work->Q);
	const tiny_MatrixNuNu R = matrix::diag<tinytype, TINY_NU>(tiny_solver.work->R);

	const int ret = tiny_precompute_and_set_cache(tiny_solver.cache,
			      tiny_solver.work->Adyn,
			      tiny_solver.work->Bdyn,
			      Q,
			      R,
			      tiny_solver.work->nx,
			      tiny_solver.work->nu,
			      tiny_solver.cache->rho,
			      0);

	if (ret != 0) {
		PX4_ERR("TinyMPC cache update failed (%d)", ret);
		return;
	}

	if (tiny_solver.settings && tiny_solver.settings->adaptive_rho) {
		tiny_initialize_sensitivity_matrices(&tiny_solver);
	}

	_weights_dirty = false;
}

void MPCAttitudeController::parametersUpdate()
{
	ModuleParams::updateParams();

	_rate_limit(0) = math::radians(_param_mc_rollrate_max.get());
	_rate_limit(1) = math::radians(_param_mc_pitchrate_max.get());
	_rate_limit(2) = math::radians(_param_mc_yawrate_max.get());

	_yaw_weight = _param_mc_yaw_weight.get();

	_q_weight_x = sanitize_weight(_param_mpc_att_q_x.get(), k_default_q_weights[0]);
	_q_weight_y = sanitize_weight(_param_mpc_att_q_y.get(), k_default_q_weights[1]);
	_q_weight_z = sanitize_weight(_param_mpc_att_q_z.get(), k_default_q_weights[2]);
	_rate_ref_enabled = (_param_mpc_att_rref_en.get() == 1);

	_weights_dirty = true;
	applyCostWeights();
}

void MPCAttitudeController::setRateReference(const matrix::Vector3f &rate_ref, hrt_abstime att_sp_timestamp, bool valid)
{
	_rate_ref_valid = valid && PX4_ISFINITE(rate_ref(0)) && PX4_ISFINITE(rate_ref(1)) && PX4_ISFINITE(rate_ref(2));
	_rate_ref = _rate_ref_valid ? rate_ref : matrix::Vector3f(0.f, 0.f, 0.f);
	_rate_ref_sp_timestamp = att_sp_timestamp;
}

void MPCAttitudeController::clampRates(matrix::Vector3f &rates) const
{
	for (int axis = 0; axis < 3; axis++) {
		float limit = _rate_limit(axis);

		if (!PX4_ISFINITE(limit) || limit < 0.1f) {
			limit = 0.1f;
		}

		rates(axis) = math::constrain(rates(axis), -limit, limit);
	}
}

matrix::Quatf MPCAttitudeController::canonicalizeAttitude(const matrix::Quatf &q_in)
{
	matrix::Quatf q = q_in;

	if (!_last_attitude_q_valid) {
		_last_attitude_q = q;
		_last_attitude_q_valid = true;
		return q;
	}

	if (q.dot(_last_attitude_q) < 0.f) {
		q *= -1.f;
		_sign_flip_detected = true;
	}

	_last_attitude_q = q;
	return q;
}


int MPCAttitudeController::solverMaxIterations() const
{
	return tiny_solver.settings ? static_cast<int>(tiny_solver.settings->max_iter) : -1;
}

void MPCAttitudeController::setSuccessiveLinearization(const vehicle_attitude_s &att,
		const vehicle_angular_velocity_s &rate)
{
	if (!ensureSolverInitialized() || !tiny_solver.work) {
		return;
	}

	if (!finiteQuaternion(att.q)) {
		return;
	}

	matrix::Quatf q_current = normalizedQuaternion(att.q);
	q_current = canonicalizeAttitude(q_current);
	matrix::Vector3f omega(0.f, 0.f, 0.f);

	if (PX4_ISFINITE(rate.xyz[0]) && PX4_ISFINITE(rate.xyz[1]) && PX4_ISFINITE(rate.xyz[2])) {
		omega(0) = rate.xyz[0];
		omega(1) = rate.xyz[1];
		omega(2) = rate.xyz[2];
		_have_rate_sample = true;
	} else {
		_have_rate_sample = false;
	}

	_latest_body_rate = omega;

	const hrt_abstime now = hrt_absolute_time();
	float dt = k_default_dt_s;

	if (_last_linearization_time > 0 && now > _last_linearization_time) {
		dt = math::constrain(static_cast<float>(now - _last_linearization_time) * 1e-6f, k_min_dt_s, k_max_dt_s);
	}

	_last_linearization_time = now;
	_model_dt_s = dt;

	// const hrt_abstime lin_start = hrt_absolute_time();
	(void)tiny_set_attitude_dynamics(&tiny_solver,
		      q_current(0), q_current(1), q_current(2), q_current(3),
		      omega(0), omega(1), omega(2),
		      dt,
		      1,
		      k_verbose_off);
	// const hrt_abstime lin_time_us = hrt_absolute_time() - lin_start;
	//
	// static hrt_abstime last_lin_log_time{0};
	// if (last_lin_log_time == 0 || hrt_elapsed_time(&last_lin_log_time) >= 1000000) {
	// 	PX4_INFO("att_mpc: lin_time_us=%llu",
	// 		 static_cast<unsigned long long>(lin_time_us));
	// 	last_lin_log_time = hrt_absolute_time();
	// }
}

void MPCAttitudeController::setMPCSetpoints(const vehicle_attitude_setpoint_s &att_sp,
		   const matrix::Quatf &q_current)
{
	tiny_MatrixNxN x_ref;
	x_ref.setZero();

	tiny_MatrixNuNm1 u_ref;
	u_ref.setZero();

	matrix::Quatf q_reference = _last_attitude_sp;

	if (finiteQuaternion(att_sp.q_d)) {
		q_reference = normalizedQuaternion(att_sp.q_d);
		_last_attitude_sp = q_reference;
	}

	const hrt_abstime now = hrt_absolute_time();
	const bool use_rate_ref = _rate_ref_enabled && _rate_ref_valid &&
				  att_sp.timestamp == _rate_ref_sp_timestamp &&
				  now >= att_sp.timestamp && (now - att_sp.timestamp) < k_rate_ref_timeout;

	for (int k = 0; k < TINY_N; k++) {
		matrix::Quatf q_reference_k = q_reference;

		if (use_rate_ref) {
			// attitude reference at knot k: the setpoint rotated (world frame) with the reference rotation rate
			// from the setpoint's time to the knot's time
			const float t_k = static_cast<float>(now - att_sp.timestamp) * 1e-6f + static_cast<float>(k) * _model_dt_s;
			q_reference_k = matrix::Quatf(matrix::AxisAnglef(_rate_ref * t_k)) * q_reference;
			q_reference_k.normalize();
		}

		matrix::Quatf q_reference_weighted = applyYawWeight(q_current, q_reference_k, _yaw_weight);

		if (q_reference_weighted.dot(q_current) < 0.f) {
			q_reference_weighted *= -1.f;
		}

		x_ref(0, k) = q_reference_weighted(0);
		x_ref(1, k) = q_reference_weighted(1);
		x_ref(2, k) = q_reference_weighted(2);
		x_ref(3, k) = q_reference_weighted(3);
	}

	if (use_rate_ref) {
		// input reference: the reference rotation rate in the vehicle's actual body frame; rotating with the
		// reference is free, the rate cost acts on the deviation only. Yaw keeps the existing yaw-rate feedforward path.
		const matrix::Vector3f rate_ref_body = q_current.rotateVectorInverse(_rate_ref);

		for (int k = 0; k < TINY_NM1; k++) {
			u_ref(0, k) = rate_ref_body(0);
			u_ref(1, k) = rate_ref_body(1);
			u_ref(2, k) = 0.f;
		}
	}

	(void)tiny_set_x_ref(&tiny_solver, x_ref);
	(void)tiny_set_u_ref(&tiny_solver, u_ref);
}

void MPCAttitudeController::computeRateSetpoints(const vehicle_attitude_s &att,
				 const vehicle_attitude_setpoint_s &att_sp,
				 vehicle_rates_setpoint_s &rate_sp)
{
	const hrt_abstime now = hrt_absolute_time();

	// if setpoints are not finite, dont set any rates
	rate_sp = {};
	rate_sp.timestamp = now;
	rate_sp.thrust_body[0] = PX4_ISFINITE(att_sp.thrust_body[0]) ? att_sp.thrust_body[0] : 0.f;
	rate_sp.thrust_body[1] = PX4_ISFINITE(att_sp.thrust_body[1]) ? att_sp.thrust_body[1] : 0.f;
	rate_sp.thrust_body[2] = PX4_ISFINITE(att_sp.thrust_body[2]) ? att_sp.thrust_body[2] : 0.f;
	rate_sp.reset_integral = false;

	if (!finiteQuaternion(att.q)) {
		return;
	}

	// normalize
	matrix::Quatf q_current = normalizedQuaternion(att.q);
	q_current = canonicalizeAttitude(q_current);
	float yaw_rate_ff = 0.f;

	if (PX4_ISFINITE(att_sp.yaw_sp_move_rate)) {
		yaw_rate_ff = att_sp.yaw_sp_move_rate;
	}

	matrix::Quatf q_reference = _last_attitude_sp;

	if (finiteQuaternion(att_sp.q_d)) {
		q_reference = normalizedQuaternion(att_sp.q_d);
		_last_attitude_sp = q_reference;
	}

	matrix::Quatf q_reference_weighted = applyYawWeight(q_current, q_reference, _yaw_weight);

	if (q_reference_weighted.dot(q_current) < 0.f) {
		q_reference_weighted *= -1.f;
	}

	// if solver not
	if (!ensureSolverInitialized() || !tiny_solver.work || !tiny_solver.cache || !tiny_solver.settings) {
		return;
	}

	applyCostWeights();

	tiny_VectorNx x0(TINY_NX);
	x0(0) = q_current(0);
	x0(1) = q_current(1);
	x0(2) = q_current(2);
	x0(3) = q_current(3);

	// setting reference
	if (tiny_set_x0(&tiny_solver, x0) != 0) {
		return;
	}

	setMPCSetpoints(att_sp, q_current);

	if (tiny_solver.settings->check_termination <= 0) {
		tiny_solver.settings->check_termination = 1;
	}

	if (_solver_max_iter > 0) {
		tiny_solver.settings->max_iter = _solver_max_iter;

	} else if (tiny_solver.settings->max_iter <= 0) {
		tiny_solver.settings->max_iter = k_solver_max_iter;
	}

	matrix::Vector3f rates_cmd(0.f, 0.f, 0.f);
	if ((_sign_flip_detected || _reset_warm_start) && tiny_solver.solution) {
		for (int k = 0; k < TINY_N; ++k) {
			tiny_solver.solution->x.col(k) = x0;
		}
		tiny_solver.solution->u.setZero();
		tiny_solver.solution->solved = 0;
		tiny_solver.solution->iter = 0;
		if (tiny_solver.work) {
			tiny_solver.work->g.setZero();
			tiny_solver.work->y.setZero();
			tiny_solver.work->primal_residual_state = static_cast<tinytype>(0.f);
			tiny_solver.work->primal_residual_input = static_cast<tinytype>(0.f);
			tiny_solver.work->dual_residual_state = static_cast<tinytype>(0.f);
			tiny_solver.work->dual_residual_input = static_cast<tinytype>(0.f);
		}
		_sign_flip_detected = false;
		_reset_warm_start = false;
	}
	// const hrt_abstime solve_start = hrt_absolute_time();
	const int exitflag = tiny_solve(&tiny_solver);
	_last_solver_iter = tiny_solver.work ? static_cast<int>(tiny_solver.work->iter) : -1;
	// const hrt_abstime solve_time_us = hrt_absolute_time() - solve_start;

	// static hrt_abstime last_log_time{0};
	// if (last_log_time == 0 || hrt_elapsed_time(&last_log_time) >= 1000000) {
	// 	const int iter = tiny_solver.work ? tiny_solver.work->iter : -1;
	// 	PX4_INFO("att_mpc: iter=%d solve_time_us=%llu",
	// 		 iter, static_cast<unsigned long long>(solve_time_us));
	// 	last_log_time = hrt_absolute_time();
	// }

	if (tiny_solver.work &&
	    PX4_ISFINITE(static_cast<float>(tiny_solver.work->u(0, 0))) &&
	    PX4_ISFINITE(static_cast<float>(tiny_solver.work->u(1, 0))) &&
	    PX4_ISFINITE(static_cast<float>(tiny_solver.work->u(2, 0)))) {
		rates_cmd(0) = static_cast<float>(tiny_solver.work->u(0, 0));
		rates_cmd(1) = static_cast<float>(tiny_solver.work->u(1, 0));
		rates_cmd(2) = static_cast<float>(tiny_solver.work->u(2, 0));
		rates_cmd(2) += yaw_rate_ff;
	} else {
		return;
	}

	if (!finiteVector3(rates_cmd)) {
		return;
	}

	if (_have_rate_sample) {
		matrix::Quatf q_ref = q_reference_weighted;
		if (q_ref.dot(q_current) < 0.f) {
			q_ref *= -1.f;
		}

		matrix::Quatf q_err = q_current.inversed() * q_ref;
		if (q_err(0) < 0.f) {
			q_err *= -1.f;
		}

		// const float q0 = math::constrain(q_err(0), -1.f, 1.f);
		// const float att_err = 2.f * acosf(q0);
		// const float rate_norm = _latest_body_rate.norm();

		// if (att_err < k_attitude_deadband_rad &&
		//     rate_norm < k_rate_deadband_rad_s &&
		//     fabsf(yaw_rate_ff) < k_yaw_rate_deadband_rad_s) {
		// 	rates_cmd.setZero();
		// }
	}

	clampRates(rates_cmd);

	rate_sp.roll = rates_cmd(0);
	rate_sp.pitch = rates_cmd(1);
	rate_sp.yaw = rates_cmd(2);

	if (tiny_solver.work && tiny_solver.settings &&
	    (exitflag != 0 || tiny_solver.work->iter >= tiny_solver.settings->max_iter)) {
		_reset_warm_start = true;
	}
}
