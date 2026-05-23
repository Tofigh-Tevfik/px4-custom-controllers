/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// dfbc_attitude_control.hpp
// inheretes from CustomPosController
// implements differential flatness based controller

#pragma once
#include "custom_pos_controller.hpp"

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <lib/slew_rate/SlewRate.hpp>

#include <matrix/matrix/math.hpp>

using namespace time_literals;

class DfbcAttitudeController :
    public ModuleParams,
    public CustomPosController
{
public:
    DfbcAttitudeController(ModuleParams *parent);

    void computeSetpoints(const vehicle_local_position_s& local_pos,
                          const multi_trajectory_setpoint_s& multi_ref,
                          vehicle_attitude_setpoint_s& att_sp) override;

    void computeRateSetpoints(const vehicle_attitude_s& att,
                              const vehicle_attitude_setpoint_s& att_sp,
                              vehicle_rates_setpoint_s& rate_sp) override;

    void jerkEstimator();

    void parametersUpdate() override;
    void setHoverThrust(const float hover_thrust) override;
    void setDt(const float dt) override;

private:
    bool _hover_thrust_valid{false};
    float _hover_thrust{0.5f};
    float _min_thrust{0.6f}; // 1 = mg
    float _max_thrust{1.4f};
    float _max_tilt{50.0f};
    float _thrust_xy_margin{0.0f};

    float _dt_s{0.01f};
    float _dt_s_accum{0.0f};
    SlewRate<float> _tilt_limit_slew_rate{};
    bool _tilt_limit_slew_initialized{false};

    // dynamic params
    static constexpr float _gravity = 9.80665f;
    const matrix::Vector3f _g_vec{0.f, 0.f, _gravity};

    // control gains
    matrix::Vector3f K_r{0.f, 0.f, 0.f}; // position
    matrix::Vector3f K_v{0.f, 0.f, 0.f}; // velocity
    matrix::Vector3f K_q{0.f, 0.f, 0.f}; // attitude

    matrix::Vector3f _vel_int{0.f, 0.f, 0.f};
    matrix::Vector3f _gain_vel_i{0.f, 0.f, 0.f};
    matrix::Vector3f _acc_sp{0.f, 0.f, 0.f};
    float _arw_gain{0.f};

    // detecting false setpoints and hovering
    // params
    hrt_abstime _last_valid_ref_time{0};
    bool _hover_fallback_active{false};
    bool _was_hover_active{false};

    static constexpr hrt_abstime REF_TIMEOUT_US = 200_ms;
    matrix::Vector3f _hover_position;
    float _hover_yaw{0.0f};

    static constexpr float HOVER_VEL = 0.f;
    static constexpr float HOVER_ACCEL = 0.f;
    static constexpr float HOVER_YAW_RATE = 0.f;

    float _w_min{-6.0f};
    float _w_max{6.0f};
    matrix::Vector3f _mc_rate_limit{6.f, 6.f, 4.f};
    float _yaw_weight{0.4f};

    matrix::Vector3f _accel_ref{0.f, 0.f, 0.f};
    matrix::Vector3f _accel_ref_prev{0.f, 0.f, 0.f};
    matrix::Vector3f _jerk_ref_filtered{0.f, 0.f, 0.f};
    hrt_abstime _last_jerk_update_time{0};
    bool _jerk_estimator_initialized{false};


    // parameters
    DEFINE_PARAMETERS(
        (ParamFloat<px4::params::DFBC_KR_X>) _param_dfbc_kr_x,
        (ParamFloat<px4::params::DFBC_KR_Y>) _param_dfbc_kr_y,
        (ParamFloat<px4::params::DFBC_KR_Z>) _param_dfbc_kr_z,

        (ParamFloat<px4::params::DFBC_KV_X>) _param_dfbc_kv_x,
        (ParamFloat<px4::params::DFBC_KV_Y>) _param_dfbc_kv_y,
        (ParamFloat<px4::params::DFBC_KV_Z>) _param_dfbc_kv_z,

        (ParamFloat<px4::params::DFBC_KQ_X>) _param_dfbc_kq_x,
        (ParamFloat<px4::params::DFBC_KQ_Y>) _param_dfbc_kq_y,
        (ParamFloat<px4::params::DFBC_KQ_Z>) _param_dfbc_kq_z,

        (ParamFloat<px4::params::DFBC_W_MIN>) _param_dfbc_w_min,
        (ParamFloat<px4::params::DFBC_W_MAX>) _param_dfbc_w_max,

        (ParamFloat<px4::params::DFBC_MIN_THR>) _param_dfbc_min_thr,
        (ParamFloat<px4::params::DFBC_MAX_THR>) _param_dfbc_max_thr,

        (ParamFloat<px4::params::DFBC_MAX_TILT>) _param_dfbc_max_tilt,
        (ParamFloat<px4::params::MPC_THR_XY_MARG>) _param_mpc_thr_xy_marg,
        (ParamFloat<px4::params::MPC_XY_VEL_I_ACC>) _param_mpc_xy_vel_i_acc,
        (ParamFloat<px4::params::MPC_Z_VEL_I_ACC>) _param_mpc_z_vel_i_acc,
        (ParamFloat<px4::params::MPC_XY_VEL_P_ACC>) _param_mpc_xy_vel_p_acc,
        (ParamFloat<px4::params::MC_ROLLRATE_MAX>) _param_mc_rollrate_max,
        (ParamFloat<px4::params::MC_PITCHRATE_MAX>) _param_mc_pitchrate_max,
        (ParamFloat<px4::params::MC_YAWRATE_MAX>) _param_mc_yawrate_max,
        (ParamFloat<px4::params::MC_YAW_WEIGHT>) _param_mc_yaw_weight
    )
};
