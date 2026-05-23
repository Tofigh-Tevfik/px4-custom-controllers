/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// mpc_pos_control.hpp
// inheretes from CustomPosController
// implements model predictive controller

#pragma once
#include "custom_pos_controller.hpp"

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>
#include <tinympc/types.hpp>
#include <lib/slew_rate/SlewRate.hpp>

#include <matrix/matrix/math.hpp>

using namespace time_literals;

class MPCPositionController :
    public ModuleParams,
    public CustomPosController
{
public:
    MPCPositionController(ModuleParams *parent);

    void computeSetpoints(const vehicle_local_position_s& local_pos,
                          const multi_trajectory_setpoint_s& multi_ref,
                          vehicle_attitude_setpoint_s& att_sp) override;

    void parametersUpdate() override;
    void setHoverThrust(const float hover_thrust) override;
    void setDt(const float dt) override;

private:
    bool ensureSolverInitialized();
    void applyCostWeights();

    void setMPCSetpoints(const vehicle_local_position_s &local_pos,
                         const multi_trajectory_setpoint_s& multi_ref,
                         float& psi,
                         float& psidot,
                         matrix::Vector3f &a_ff,
                         matrix::Vector3f &v_ref);

    bool _hover_thrust_valid{false};
    float _hover_thrust{0.5f};
    float _min_thrust{0.6f}; // 1 = mg
    float _max_thrust{2.0f};
    float _max_tilt{60.0f};
    float _thrust_xy_margin{0.0f};

    float _dt_s{0.01f};
    float _dt_s_accum{0.0f};
    SlewRate<float> _tilt_limit_slew_rate{};
    bool _tilt_limit_slew_initialized{false};

    // dynamic params
    static constexpr float _gravity = 9.80665f;
    const matrix::Vector3f _g_vec{0.f, 0.f, _gravity};

    // detecting false setpoints and hovering
    // params
    hrt_abstime _last_valid_ref_time{0};
    bool _hover_fallback_active{false};
    bool _was_hover_active{false};

    static constexpr u_int8_t horizon = static_cast<u_int8_t>(TINYMPC_HORIZON);

    static constexpr hrt_abstime REF_TIMEOUT_US = 200_ms;
    matrix::Vector3f _hover_position;
    float _hover_yaw{0.0f};

    static constexpr float HOVER_VEL = 0.f;
    static constexpr float HOVER_ACCEL = 0.f;
    static constexpr float HOVER_YAW_RATE = 0.f;

    bool _solver_initialized{false};
    bool _solver_init_attempted{false};

    matrix::Vector3f _vel_int{0.f, 0.f, 0.f};
    matrix::Vector3f _gain_vel_i{0.f, 0.f, 0.f};
    matrix::Vector3f _acc_sp{0.f, 0.f, 0.f};
    float _arw_gain{0.f};

    tiny_VectorNx _q_weights{};
    tiny_VectorNu _r_weights{};
    bool _weights_dirty{false};

    // parameters
    DEFINE_PARAMETERS(
        (ParamFloat<px4::params::MPC_MIN_THR>) _param_mpc_min_thr,
        (ParamFloat<px4::params::MPC_MAX_THR>) _param_mpc_max_thr,

        (ParamFloat<px4::params::MPC_MAX_TILT>) _param_mpc_max_tilt,
        (ParamFloat<px4::params::MPC_THR_XY_MARG>) _param_mpc_thr_xy_marg,
        (ParamFloat<px4::params::MPC_XY_VEL_I_ACC>) _param_mpc_xy_vel_i_acc,
        (ParamFloat<px4::params::MPC_Z_VEL_I_ACC>) _param_mpc_z_vel_i_acc,
        (ParamFloat<px4::params::MPC_XY_VEL_P_ACC>) _param_mpc_xy_vel_p_acc,

        (ParamFloat<px4::params::MPC_Q_X>) _param_mpc_q_x,
        (ParamFloat<px4::params::MPC_Q_Y>) _param_mpc_q_y,
        (ParamFloat<px4::params::MPC_Q_Z>) _param_mpc_q_z,
        (ParamFloat<px4::params::MPC_Q_VX>) _param_mpc_q_vx,
        (ParamFloat<px4::params::MPC_Q_VY>) _param_mpc_q_vy,
        (ParamFloat<px4::params::MPC_Q_VZ>) _param_mpc_q_vz,
        (ParamFloat<px4::params::MPC_R_AX>) _param_mpc_r_ax,
        (ParamFloat<px4::params::MPC_R_AY>) _param_mpc_r_ay,
        (ParamFloat<px4::params::MPC_R_AZ>) _param_mpc_r_az
    )
};
