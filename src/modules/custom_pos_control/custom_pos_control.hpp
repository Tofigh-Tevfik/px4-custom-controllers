// custom_pos_control.hpp
// A module to implement custom position controllers
// currently we will subscribe to: /vehicle_local_position, /vehicle_attitude, /vehicle_angular_velocity,
// /vehicle_status, /parameter_update, and custom /multi_trajectory_setpoint and /hover_thrust_estimate
// we publish to /offboard_control_mode, /vehicle_attitude_setpoint, /vehicle_rates_setpoint and /trajectory_setpoint
// current our mode only works in offboard mode
// this is not ideal we will switch back to another method later
#pragma once

#include "dfbc_attitude_controller.hpp"
#include "mpc_pos_controller.hpp"
#include "cmpc_pos_controller.hpp"
#include <mpc_attitude_controller.hpp>

#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/defines.h>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/mathlib/math/filter/NotchFilter.hpp>
#include <lib/mathlib/math/WelfordMean.hpp>
#include <lib/perf/perf_counter.h>
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>

// uORB messages
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/multi_trajectory_setpoint.h>
#include <uORB/topics/hover_thrust_estimate.h>

#include <matrix/matrix/math.hpp>

#include <drivers/drv_hrt.h>
using namespace time_literals;

#include <cstdint>

enum class ControllerType : uint8_t {
    NO_CTRL = 0,
    DFBC = 1,
    MPC = 2,
    CMPC = 3,
    PX4_DEFAULT = 4
};

class CustomPosControl :
    public ModuleBase<CustomPosControl>,
    public px4::ScheduledWorkItem,
    public ModuleParams
{
public:
    CustomPosControl();
    ~CustomPosControl();

    static int task_spawn(int argc, char *argv[]);
    static int custom_command(int argc, char *argv[]);
    int print_status() override;
    static int print_usage(const char *reason = nullptr);
    bool init();

private:
    void Run() override;
    void parametersUpdate();
    void switchController(ControllerType new_type);
    void publishOffboardControlMode(const hrt_abstime now);
    bool handlePx4DefaultForwarding(const hrt_abstime now);
    void adjustSetpointForEKFResets(const vehicle_local_position_s &local_pos,
                                    multi_trajectory_setpoint_s &setpoint,
                                    bool adjust_setpoint);
    void adjustAttitudeSetpointForEKFResets(const vehicle_attitude_s &attitude,
                                            vehicle_attitude_setpoint_s &attitude_setpoint);
    void limitTrajectorySetpoint(multi_trajectory_setpoint_s &setpoint) const;

    // publishers and subscriber
    uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};
    uORB::Subscription _att_sub{ORB_ID(vehicle_attitude)};
    uORB::Subscription _ang_vel_sub{ORB_ID(vehicle_angular_velocity)};
    uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
    uORB::Subscription _param_update_sub{ORB_ID(parameter_update)};
    uORB::Subscription _multi_ref_sub{ORB_ID(multi_trajectory_setpoint)};
    uORB::Subscription _hover_thrust_sub{ORB_ID(hover_thrust_estimate)};
    uORB::Publication<vehicle_attitude_setpoint_s>
        _att_sp_pub{ORB_ID(vehicle_attitude_setpoint)};
    uORB::Publication<vehicle_rates_setpoint_s>
        _rate_sp_pub{ORB_ID(vehicle_rates_setpoint)};
    uORB::Publication<trajectory_setpoint_s>
        _trajectory_sp_pub{ORB_ID(trajectory_setpoint)};
    uORB::Publication<offboard_control_mode_s> _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};

    int32_t _enabled{0};

    // parameter for controller selection
    // @value 1: DFBC
    // @value 2: MPC
    // @value 3: CMPC
    // @value 4: PX4_DEFAULT
    uint8_t _controller_type{0}; // default NO_CTRL
    ControllerType _active_type{ControllerType::NO_CTRL};

    // local position caching
    vehicle_local_position_s _local_pos_cached{};
    hrt_abstime _last_local_pos_time{0};
    vehicle_attitude_s _att_cached{};
    hrt_abstime _last_att_time{0};
    vehicle_angular_velocity_s _ang_vel_cached{};
    hrt_abstime _last_ang_vel_time{0};
    static constexpr hrt_abstime LOCAL_POS_TIMEOUT = 200_ms;
    static constexpr hrt_abstime ATTITUDE_TIMEOUT = 200_ms;
    static constexpr hrt_abstime ANGULAR_VEL_TIMEOUT = 200_ms;
    static constexpr hrt_abstime REF_TIMEOUT = 200_ms;
    hrt_abstime _time_stamp_last_loop{0};
    math::WelfordMean<float> _sample_interval_s{};
    float _dt_s{0.004f};
    // attitude setpoint
    vehicle_attitude_setpoint_s _att_sp{};
    // body rate setpoint
    vehicle_rates_setpoint_s _rate_sp{};

    // position controller update interval (MPC/CMPC/DFBC)
    static constexpr hrt_abstime POS_MPC_UPDATE_INTERVAL{10_ms};
    hrt_abstime _last_pos_mpc_time{0};
    // attitude MPC update interval (MPC/CMPC)
    static constexpr hrt_abstime ATT_MPC_UPDATE_INTERVAL{4_ms};
    hrt_abstime _last_att_mpc_time{0};
    // attitude DFBC update interval (DFBC)
    static constexpr hrt_abstime ATT_DFBC_UPDATE_INTERVAL{4_ms};
    hrt_abstime _last_att_dfbc_time{0};

    // timing and solver-load diagnostics ("custom_pos_control status" prints and resets the iteration statistics)
    struct IterStats {
        uint32_t calls{0};
        uint32_t capped{0};  // solves stopped by the iteration limit
        uint64_t sum{0};
        int max{0};

        void add(int iter, int limit)
        {
            if (iter < 0) { return; }

            calls++;
            sum += static_cast<uint64_t>(iter);
            max = (iter > max) ? iter : max;

            if (limit > 0 && iter >= limit) { capped++; }
        }
    };
    IterStats _pos_iter_stats{};
    IterStats _att_iter_stats{};
    perf_counter_t _pos_stage_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": position stage")};
    perf_counter_t _att_stage_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": attitude stage")};
    perf_counter_t _rate_sp_interval_perf{perf_alloc(PC_INTERVAL, MODULE_NAME": rate setpoint interval")};
    

    // velocity filters
    math::NotchFilter<matrix::Vector2f> _vel_xy_notch_filter{};
    math::NotchFilter<float> _vel_z_notch_filter{};
    AlphaFilter<matrix::Vector2f> _vel_xy_lp_filter{};
    AlphaFilter<float> _vel_z_lp_filter{};
    AlphaFilter<matrix::Vector2f> _vel_deriv_xy_lp_filter{};
    AlphaFilter<float> _vel_deriv_z_lp_filter{};

    // EKF reset counters
    uint8_t _vxy_reset_counter{0};
    uint8_t _vz_reset_counter{0};
    uint8_t _xy_reset_counter{0};
    uint8_t _z_reset_counter{0};
    uint8_t _heading_reset_counter{0};
    uint8_t _quat_reset_counter{0};

    // parameters
    DEFINE_PARAMETERS(
        (ParamInt<px4::params::CST_POS_CTRL_EN>) _param_cst_pos_en,
        (ParamInt<px4::params::CST_POS_CTRL_TYP>) _param_cst_pos_typ,
        (ParamInt<px4::params::CST_POS_MAXIT>) _param_cst_pos_maxit,
        (ParamInt<px4::params::CST_ATT_MAXIT>) _param_cst_att_maxit,
        (ParamFloat<px4::params::MPC_VEL_NF_FRQ>) _param_mpc_vel_nf_frq,
        (ParamFloat<px4::params::MPC_VEL_NF_BW>) _param_mpc_vel_nf_bw,
        (ParamFloat<px4::params::MPC_VEL_LP>) _param_mpc_vel_lp,
        (ParamFloat<px4::params::MPC_VELD_LP>) _param_mpc_veld_lp,
        (ParamFloat<px4::params::MPC_XY_VEL_MAX>) _param_mpc_xy_vel_max,
        (ParamFloat<px4::params::MPC_Z_VEL_MAX_UP>) _param_mpc_z_vel_max_up,
        (ParamFloat<px4::params::MPC_Z_VEL_MAX_DN>) _param_mpc_z_vel_max_dn
    )

    // pointer to a controller
    CustomPosController *_active_controller{nullptr};
    MPCAttitudeController _attitude_mpc_controller{this};
    
    // reference
    multi_trajectory_setpoint_s _traj_sp_tmp{};
    multi_trajectory_setpoint_s _ref{};
    hrt_abstime _last_ref_time{0};
    bool _ref_is_external{false};
};
