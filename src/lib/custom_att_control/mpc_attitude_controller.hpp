/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// mpc_attitude_controller.hpp
// inherits from CustomAttitudeController
// implements model predictive control

#pragma once

#include "custom_att_controller.hpp"

#include <uORB/topics/vehicle_angular_velocity.h>

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>

#include <matrix/matrix/math.hpp>

using namespace time_literals;

class MPCAttitudeController :
	public ModuleParams,
	public CustomAttitudeController
{
public:
	MPCAttitudeController(ModuleParams *parent);

	void computeRateSetpoints(const vehicle_attitude_s &att,
				  const vehicle_attitude_setpoint_s &att_sp,
				  vehicle_rates_setpoint_s &rate_sp) override;

	void parametersUpdate() override;

	void setSuccessiveLinearization(const vehicle_attitude_s &att,
					const vehicle_angular_velocity_s &rate);

private:
	bool ensureSolverInitialized();
	void applyCostWeights();
	matrix::Quatf canonicalizeAttitude(const matrix::Quatf &q_in);
	void setMPCSetpoints(const vehicle_attitude_setpoint_s &att_sp,
			   const matrix::Quatf &q_current);
	void clampRates(matrix::Vector3f &rates) const;

	bool _solver_initialized{false};
	bool _solver_init_attempted{false};

	hrt_abstime _last_run_time{0};
	hrt_abstime _last_linearization_time{0};

	bool _have_rate_sample{false};
	matrix::Vector3f _latest_body_rate{0.f, 0.f, 0.f};

	matrix::Quatf _last_attitude_sp{};
	matrix::Quatf _last_attitude_q{};
	bool _last_attitude_q_valid{false};
	bool _sign_flip_detected{false};
	bool _reset_warm_start{false};

	matrix::Vector3f _rate_limit{6.f, 6.f, 4.f};
	float _yaw_weight{0.4f};
	float _q_weight_x{600.f};
	float _q_weight_y{600.f};
	float _q_weight_z{30.f};
	bool _weights_dirty{false};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::MC_ROLLRATE_MAX>) _param_mc_rollrate_max,
		(ParamFloat<px4::params::MC_PITCHRATE_MAX>) _param_mc_pitchrate_max,
		(ParamFloat<px4::params::MC_YAWRATE_MAX>) _param_mc_yawrate_max,
		(ParamFloat<px4::params::MC_YAW_WEIGHT>) _param_mc_yaw_weight,
		(ParamFloat<px4::params::MPC_ATT_Q_X>) _param_mpc_att_q_x,
		(ParamFloat<px4::params::MPC_ATT_Q_Y>) _param_mpc_att_q_y,
		(ParamFloat<px4::params::MPC_ATT_Q_Z>) _param_mpc_att_q_z
	)
};
