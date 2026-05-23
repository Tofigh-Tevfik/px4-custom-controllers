/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

/**
 * @file trajectory_reader.hpp
 *
 * TrajectoryReader streams preprocessed binary trajectory files (.traj)
 * from persistent storage and publishes multi-step trajectory setpoints
 * via uORB for downstream controllers (e.g. MPC).
 *
 * The binary format is fixed-layout and optimized for deterministic
 * runtime behavior on embedded systems.
 */

#pragma once

#include <lib/motion_planning/HeadingSmoothing.hpp>
#include <lib/motion_planning/PositionSmoothing.hpp>

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/multi_trajectory_setpoint.h>
#include <uORB/topics/tracking_log_sample.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/goto_setpoint.h>
#include <uORB/topics/parameter_update.h>

#include <matrix/matrix/math.hpp>

#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>

struct TrajSample {
	float px, py, pz;
	float vx, vy, vz;
	float ax, ay, az;
	float yaw, yawspeed;
};

enum class Mode : uint8_t {
	POSITION = 0,
	TRAJECTORY = 1
};

class TrajectoryReader :
	public ModuleBase<TrajectoryReader>,
	public px4::ScheduledWorkItem,
	public ModuleParams
{
public:
	TrajectoryReader();
	~TrajectoryReader() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

	void setTrajectoryReaderMode(Mode mode);
	bool setTrajectoryId(uint8_t traj_id);
	void setPositionModeRef(const matrix::Vector3f &pos, float yaw);

    // Setting all parameters from the outside saves 300bytes flash
	void setParamMpcAccHor(const float param_mpc_acc_hor) { _mpc_acc_hor = param_mpc_acc_hor; }
	void setParamMpcAccDownMax(const float param_mpc_acc_down_max) { _mpc_acc_down_max = param_mpc_acc_down_max; }
	void setParamMpcAccUpMax(const float param_mpc_acc_up_max) { _mpc_acc_up_max = param_mpc_acc_up_max; }
	void setParamMpcJerkAuto(const float param_mpc_jerk_auto) { _position_smoothing.setMaxJerk(param_mpc_jerk_auto); }
	void setParamMpcXyCruise(const float param_mpc_xy_cruise) { _mpc_xy_cruise = param_mpc_xy_cruise; }
	void setParamMpcXyErrMax(const float param_mpc_xy_err_max) { _position_smoothing.setMaxAllowedHorizontalError(param_mpc_xy_err_max); }
	void setParamMpcXyVelMax(const float param_mpc_xy_vel_max) { _position_smoothing.setMaxVelocityXY(param_mpc_xy_vel_max); }
	void setParamMpcYawrautoMax(const float param_mpc_yawrauto_max) { _mpc_yawrauto_max = param_mpc_yawrauto_max; }
	void setParamMpcYawrautoAcc(const float param_mpc_yawrauto_acc) { _mpc_yawrauto_acc = param_mpc_yawrauto_acc; }
	void setParamMpcZVAutoDn(const float param_mpc_z_v_auto_dn) { _mpc_z_v_auto_dn = param_mpc_z_v_auto_dn; }
	void setParamMpcZVAutoUp(const float param_mpc_z_v_auto_up) { _mpc_z_v_auto_up = param_mpc_z_v_auto_up; }

private:
	void Run() override;
	void parametersUpdate();

	// trajectory handling
	bool loadTrajectoryFile(uint8_t traj_id);
	void clearLoadedTrajectory();
	bool loadNextHorizon();
	void publishSetpoint(const matrix::Vector3f &current_pos);
	void updateControllerTypeCache();

	// smoothing helpers
	void resetSmoothers(const matrix::Vector3f &pos, float yaw);
	void setPositionSmootherLimits(const goto_setpoint_s &sp);
	void setHeadingSmootherLimits(const goto_setpoint_s &sp);

	static constexpr size_t MAX_HORIZON = 20;

	// uORB
	uORB::Subscription _param_update_sub{ORB_ID(parameter_update)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};
	uORB::Publication<multi_trajectory_setpoint_s> _pub{ORB_ID(multi_trajectory_setpoint)};
	uORB::Publication<tracking_log_sample_s> _tracking_sample_pub{ORB_ID(tracking_log_sample)};

	// smoothers
	PositionSmoothing _position_smoothing;
	HeadingSmoothing _heading_smoothing;

	// buffer
	TrajSample _buffer[MAX_HORIZON]{};
	size_t _buffer_len{0};

	// trajectory state
	TrajSample *_loaded_samples{nullptr};
	uint32_t _loaded_sample_count{0};
	uint8_t _loaded_traj_id{0};
	bool _trajectory_loaded{false};
	uint8_t _traj_id{0};
	uint32_t _num_samples{0};
	uint32_t _cursor{0};
	bool _eof{false};

	// tracking metadata published asynchronously for tracking_logger
	uint32_t _tracking_run_id{0};
	int32_t _controller_type_cached{0};
	bool _trajectory_complete_reported{false};

	// mode & state
	Mode _mode{Mode::POSITION};
	vehicle_status_s _status{};
	uint8_t _prev_nav_state{vehicle_status_s::NAVIGATION_STATE_MAX};
	bool _need_traj_offset{false};
	bool _traj_offset_valid{false};
	matrix::Vector3f _traj_offset{};

	bool _need_pos_offset{false};
	bool _pos_offset_valid{false};
	matrix::Vector3f _pos_offset{};

	// position mode
	matrix::Vector3f _pos_target{};
	float _pos_yaw{0.f};
	bool _need_reset{true};

	// parameters (injected externally or via PX4 params)
	float _mpc_acc_hor{0.f};
	float _mpc_xy_cruise{0.f};
	float _mpc_z_v_auto_up{0.f};
	float _mpc_z_v_auto_dn{0.f};
	float _mpc_acc_up_max{0.f};
	float _mpc_acc_down_max{0.f};
	float _mpc_yawrauto_max{0.f};
	float _mpc_yawrauto_acc{0.f};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::MPC_ACC_HOR>) _param_mpc_acc_hor,
		(ParamFloat<px4::params::MPC_ACC_DOWN_MAX>) _param_mpc_acc_down_max,
		(ParamFloat<px4::params::MPC_ACC_UP_MAX>) _param_mpc_acc_up_max,
		(ParamFloat<px4::params::MPC_JERK_AUTO>) _param_mpc_jerk_auto,
		(ParamFloat<px4::params::MPC_XY_CRUISE>) _param_mpc_xy_cruise,
		(ParamFloat<px4::params::MPC_XY_ERR_MAX>) _param_mpc_xy_err_max,
		(ParamFloat<px4::params::MPC_XY_VEL_MAX>) _param_mpc_xy_vel_max,
		(ParamFloat<px4::params::MPC_YAWRAUTO_MAX>) _param_mpc_yawrauto_max,
		(ParamFloat<px4::params::MPC_YAWRAUTO_ACC>) _param_mpc_yawrauto_acc,
		(ParamFloat<px4::params::MPC_Z_V_AUTO_DN>) _param_mpc_z_v_auto_dn,
		(ParamFloat<px4::params::MPC_Z_V_AUTO_UP>) _param_mpc_z_v_auto_up
	)
};
