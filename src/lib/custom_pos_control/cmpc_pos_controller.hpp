// mpc_pos_control.hpp
// inheretes from CustomPosController
// implements model predictive controller

#pragma once
#include "custom_pos_controller.hpp"
#include "flatness_rate_reference.hpp"

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>
#include <lib/slew_rate/SlewRate.hpp>
#include <lib/perf/perf_counter.h>

#include <matrix/matrix/math.hpp>

using namespace time_literals;

class CMPCPositionController :
    public ModuleParams,
    public CustomPosController
{
public:
    CMPCPositionController(ModuleParams *parent);

    void computeSetpoints(const vehicle_local_position_s& local_pos,
                          const multi_trajectory_setpoint_s& multi_ref,
                          vehicle_attitude_setpoint_s& att_sp) override;

    void parametersUpdate() override;
    void setHoverThrust(const float hover_thrust) override;
    void setDt(const float dt) override;
    bool getRateReference(matrix::Vector3f &rate_ref) const override;
    int lastSolverIterations() const override { return _last_solver_iter; }
    int solverMaxIterations() const override;
    void setSolverMaxIterations(int max_iter) override { _solver_max_iter = max_iter; }
    ~CMPCPositionController() override { perf_free(_fhr_perf); }

private:
    bool ensureSolverInitialized();

    void setCMPCSetpoints(const vehicle_local_position_s &local_pos,
                         const multi_trajectory_setpoint_s& multi_ref,
                         float& psi,
                         float& psidot,
                         matrix::Vector3f &a_ff,
                         matrix::Vector3f &v_ref);
    
    void setCMPCWeights(const multi_trajectory_setpoint_s& multi_ref);
    void setConvSignal();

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

    // rate reference for the attitude MPC (flatness_rate_reference.hpp)
    flatness::ReferenceJerk _jerk_est{};
    matrix::Vector3f _jerk_ref{0.f, 0.f, 0.f};
    bool _jerk_ref_valid{false};
    matrix::Vector3f _rate_ref{0.f, 0.f, 0.f};
    bool _rate_ref_valid{false};

    perf_counter_t _fhr_perf{perf_alloc(PC_ELAPSED, "cmpc: stage riccati")};

    // dynamic params
    static constexpr float _gravity = 9.80665f;
    const matrix::Vector3f _g_vec{0.f, 0.f, _gravity};

    // detecting false setpoints and hovering
    // params
    hrt_abstime _last_valid_ref_time{0};
    bool _hover_fallback_active{false};
    int _last_solver_iter{-1};
    int _solver_max_iter{0};
    bool _was_hover_active{false};

    static const u_int8_t horizon = 10;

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

    // cmpc parameters
    int _W0{0};
    int _WR{2};
    int _WL{5};
    int _WD{2};

    matrix::Vector<float, horizon> conv_signal; // convolution signal

    static constexpr int NUM_POS_VEL_STATES = 3;

    matrix::Vector3f _pos_weights_min{50.f, 50.f, 80.f};
    matrix::Vector3f _pos_weights_max{200.f, 200.f, 300.f};

    matrix::Vector3f _vel_weights_min{20.f, 20.f, 20.f};
    matrix::Vector3f _vel_weights_max{50.f, 50.f, 50.f};


    // parameters
    DEFINE_PARAMETERS(
        (ParamFloat<px4::params::MPC_MIN_THR>) _param_mpc_min_thr,
        (ParamFloat<px4::params::MPC_MAX_THR>) _param_mpc_max_thr,

        (ParamFloat<px4::params::MPC_MAX_TILT>) _param_mpc_max_tilt,
        (ParamInt<px4::params::MPC_CONE_EN>) _param_mpc_cone_en,
        (ParamInt<px4::params::CMPC_FHR_EN>) _param_cmpc_fhr_en,
        (ParamInt<px4::params::CMPC_RIC_FULL>) _param_cmpc_ric_full,
        (ParamFloat<px4::params::MPC_RREF_TBRK>) _param_mpc_rref_tbrk,
        (ParamInt<px4::params::MPC_RREF_JSMTH>) _param_mpc_rref_jsmth,
        (ParamFloat<px4::params::MPC_THR_XY_MARG>) _param_mpc_thr_xy_marg,
        (ParamFloat<px4::params::MPC_XY_VEL_I_ACC>) _param_mpc_xy_vel_i_acc,
        (ParamFloat<px4::params::MPC_Z_VEL_I_ACC>) _param_mpc_z_vel_i_acc,
        (ParamFloat<px4::params::MPC_XY_VEL_P_ACC>) _param_mpc_xy_vel_p_acc,

        (ParamFloat<px4::params::CMPC_QX_MIN>) _param_cmpc_x_min,
        (ParamFloat<px4::params::CMPC_QX_MAX>) _param_cmpc_x_max,

        (ParamFloat<px4::params::CMPC_QY_MIN>) _param_cmpc_y_min,
        (ParamFloat<px4::params::CMPC_QY_MAX>) _param_cmpc_y_max,

        (ParamFloat<px4::params::CMPC_QZ_MIN>) _param_cmpc_z_min,
        (ParamFloat<px4::params::CMPC_QZ_MAX>) _param_cmpc_z_max,

        (ParamFloat<px4::params::CMPC_QVX_MIN>) _param_cmpc_vx_min,
        (ParamFloat<px4::params::CMPC_QVX_MAX>) _param_cmpc_vx_max,

        (ParamFloat<px4::params::CMPC_QVY_MIN>) _param_cmpc_vy_min,
        (ParamFloat<px4::params::CMPC_QVY_MAX>) _param_cmpc_vy_max,

        (ParamFloat<px4::params::CMPC_QVZ_MIN>) _param_cmpc_vz_min,
        (ParamFloat<px4::params::CMPC_QVZ_MAX>) _param_cmpc_vz_max,

        (ParamInt<px4::params::CMPC_SIGNAL_W0>) _param_cmpc_w0,
        (ParamInt<px4::params::CMPC_SIGNAL_WR>) _param_cmpc_wr,
        (ParamInt<px4::params::CMPC_SIGNAL_WL>) _param_cmpc_wl,
        (ParamInt<px4::params::CMPC_SIGNAL_WD>) _param_cmpc_wd
    )
};
