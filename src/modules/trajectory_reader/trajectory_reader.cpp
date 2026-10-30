/**
 * @file trajectory_reader.cpp
 * 
 * Implements the TrajectoryReader scheduled work item.
 * Handles file I/O, trajectory buffering, and periodic publication.
 */


#include "trajectory_reader.hpp"
#include <parameters/param.h>
#include <drivers/drv_hrt.h>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <cstdlib>

using namespace time_literals;

TrajectoryReader::TrajectoryReader() :
    ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::trajectory_reader),
    ModuleParams(nullptr)
{
    PX4_INFO("TrajectoryReader constructed");

    parametersUpdate();
	updateControllerTypeCache();
	_need_pos_offset = true;
}

TrajectoryReader::~TrajectoryReader() {
    PX4_INFO("TrajectoryReader destructed");

    ScheduleClear();
	clearLoadedTrajectory();
}

bool TrajectoryReader::init() {
    ScheduleOnInterval(10_ms);
    return true;
}

void TrajectoryReader::parametersUpdate() {
    ModuleParams::updateParams();

    setParamMpcAccHor(_param_mpc_acc_hor.get());
	setParamMpcAccDownMax(_param_mpc_acc_down_max.get());
	setParamMpcAccUpMax(_param_mpc_acc_up_max.get());
	setParamMpcJerkAuto(_param_mpc_jerk_auto.get());
	setParamMpcXyCruise(_param_mpc_xy_cruise.get());
	setParamMpcXyErrMax(_param_mpc_xy_err_max.get());
	setParamMpcXyVelMax(_param_mpc_xy_vel_max.get());
	setParamMpcYawrautoMax(_param_mpc_yawrauto_max.get());
	setParamMpcYawrautoAcc(_param_mpc_yawrauto_acc.get());
	setParamMpcZVAutoDn(_param_mpc_z_v_auto_dn.get());
	setParamMpcZVAutoUp(_param_mpc_z_v_auto_up.get());
}

void TrajectoryReader::updateControllerTypeCache()
{
	static param_t param_cst_pos_ctrl_typ = PARAM_INVALID;
	static bool param_lookup_done = false;

	if (!param_lookup_done) {
		param_cst_pos_ctrl_typ = param_find("CST_POS_CTRL_TYP");
		param_lookup_done = true;
	}

	if (param_cst_pos_ctrl_typ == PARAM_INVALID) {
		return;
	}

	int32_t controller_type = _controller_type_cached;

	if (param_get(param_cst_pos_ctrl_typ, &controller_type) == PX4_OK) {
		_controller_type_cached = controller_type;
	}
}

void TrajectoryReader::clearLoadedTrajectory()
{
	free(_loaded_samples);
	_loaded_samples = nullptr;
	_loaded_sample_count = 0;
	_loaded_traj_id = 0;
	_trajectory_loaded = false;
	_num_samples = 0;
	_cursor = 0;
	_traj_start_time = 0;
	_eof = true;
	_buffer_len = 0;
	_trajectory_complete_reported = false;
}

bool TrajectoryReader::loadTrajectoryFile(uint8_t traj_id)
{
	char path[128];
	snprintf(path, sizeof(path),
		 PX4_STORAGEDIR "/trajectories/id_%u.traj",
		 traj_id);

	struct stat st{};

	if (stat(path, &st) != 0) {
		PX4_ERR("Trajectory file does not exist: %s (%d: %s)", path, errno, strerror(errno));
		return false;
	}

	if (st.st_size <= 0 || (st.st_size % sizeof(TrajSample) != 0)) {
		PX4_ERR("Invalid trajectory file: %s (%llu bytes)",
			path,
			static_cast<unsigned long long>(st.st_size));
		return false;
	}

	const uint64_t sample_count64 = static_cast<uint64_t>(st.st_size) / sizeof(TrajSample);

	if (sample_count64 > UINT32_MAX) {
		PX4_ERR("Trajectory file too large: %s", path);
		return false;
	}

	if (sample_count64 > (SIZE_MAX / sizeof(TrajSample))) {
		PX4_ERR("Trajectory file too large for RAM: %s", path);
		return false;
	}

	const size_t bytes_total = static_cast<size_t>(sample_count64) * sizeof(TrajSample);
	TrajSample *new_samples = reinterpret_cast<TrajSample *>(malloc(bytes_total));

	if (new_samples == nullptr) {
		PX4_ERR("Failed allocating trajectory %u (%llu samples)",
			traj_id,
			static_cast<unsigned long long>(sample_count64));
		return false;
	}

	const int fd = open(path, O_RDONLY);

	if (fd < 0) {
		PX4_ERR("Failed opening trajectory file: %s (%d: %s)", path, errno, strerror(errno));
		free(new_samples);
		return false;
	}

	size_t bytes_read = 0;

	while (bytes_read < bytes_total) {
		const ssize_t bytes = read(fd,
					   reinterpret_cast<char *>(new_samples) + bytes_read,
					   bytes_total - bytes_read);

		if (bytes <= 0) {
			const int saved_errno = errno;
			close(fd);
			free(new_samples);
			PX4_ERR("Failed reading trajectory file: %s (%d: %s)", path, saved_errno, strerror(saved_errno));
			return false;
		}

		bytes_read += static_cast<size_t>(bytes);
	}

	close(fd);

	free(_loaded_samples);
	_loaded_samples = new_samples;
	_loaded_sample_count = static_cast<uint32_t>(sample_count64);
	_loaded_traj_id = traj_id;
	_trajectory_loaded = true;
	_num_samples = _loaded_sample_count;
	_cursor = 0;
	_traj_start_time = 0;
	_eof = false;
	_buffer_len = 0;
	_trajectory_complete_reported = false;

	PX4_INFO("Loaded trajectory %u into RAM (%u samples)",
		 traj_id,
		 static_cast<unsigned>(_loaded_sample_count));
	return true;
}

bool TrajectoryReader::loadNextHorizon(hrt_abstime now)
{
	if (!_trajectory_loaded || _loaded_samples == nullptr || _loaded_sample_count == 0) {
		return false;
	}

	// The reference advances with elapsed time, not by one sample per Run(): a cycle that is skipped (no new local
	// position) or late must not slow the trajectory down, or the v/a feedforward outruns the reference position.
	// The index is rounded to a whole sample so the published samples stay the exact file values, which the MPC/CMPC
	// jerk estimate matches between consecutive messages.
	if (_traj_start_time == 0) {
		_traj_start_time = now;
	}

	const uint64_t elapsed_samples = (now - _traj_start_time + SAMPLE_INTERVAL_US / 2) / SAMPLE_INTERVAL_US;
	const uint32_t last_index = _loaded_sample_count - 1U;
	_cursor = (elapsed_samples < last_index) ? static_cast<uint32_t>(elapsed_samples) : last_index;

	for (size_t i = 0; i < MAX_HORIZON; ++i) {
		const uint32_t desired_index = _cursor + static_cast<uint32_t>(i);
		const uint32_t sample_index = (desired_index < _loaded_sample_count) ? desired_index : last_index;
		_buffer[i] = _loaded_samples[sample_index];
	}

	_buffer_len = MAX_HORIZON;
	_eof = (_cursor == last_index);

	return true;
}

void TrajectoryReader::publishSetpoint(const matrix::Vector3f &current_pos) {
	(void)current_pos;

    if (_buffer_len < MAX_HORIZON) {
        return;
    }

    multi_trajectory_setpoint_s ref{};

    ref.timestamp = hrt_absolute_time();
    ref.horizon_length = MAX_HORIZON;
    ref.valid = true;

    for (size_t i = 0; i < MAX_HORIZON; ++i) {
        const TrajSample &s = _buffer[i];

        ref.position_x[i] = s.px;
        ref.position_y[i] = s.py;
        ref.position_z[i] = s.pz;

		if (_mode == Mode::TRAJECTORY && _traj_offset_valid) {
			ref.position_x[i] += _traj_offset(0);
			ref.position_y[i] += _traj_offset(1);
			ref.position_z[i] += _traj_offset(2);
		}

        ref.velocity_x[i] = s.vx;
        ref.velocity_y[i] = s.vy;
        ref.velocity_z[i] = s.vz;

        ref.accel_x[i] = s.ax;
        ref.accel_y[i] = s.ay;
        ref.accel_z[i] = s.az;

        ref.yaw[i] = s.yaw;
        ref.yawspeed[i] = s.yawspeed;
    }

	_pub.publish(ref);

	if (_mode == Mode::TRAJECTORY && !_trajectory_complete_reported) {
		tracking_log_sample_s sample{};
		sample.timestamp = hrt_absolute_time();
		sample.setpoint_timestamp = ref.timestamp;
		sample.run_id = _tracking_run_id;
		sample.traj_id = _traj_id;
		sample.controller_type = _controller_type_cached;
		sample.ref_position[0] = ref.position_x[0];
		sample.ref_position[1] = ref.position_y[0];
		sample.ref_position[2] = ref.position_z[0];

		_tracking_sample_pub.publish(sample);
	}
}

void TrajectoryReader::Run()
{
	if (should_exit()) {
		clearLoadedTrajectory();
		exit_and_cleanup();
		return;
	}

	// only update parameters when params are updated
	if (_param_update_sub.updated()) {
		_param_update_sub.copy(nullptr);
		parametersUpdate();
		updateControllerTypeCache();
	}

	_vehicle_status_sub.update(&_status);
	// deceted offboard entry
	const bool entered_offboard =
		(_prev_nav_state != vehicle_status_s::NAVIGATION_STATE_OFFBOARD) &&
		(_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD);

	_prev_nav_state = _status.nav_state;
	// only publish when vehicle is ARMED && in OFFBOARD
	if (_status.nav_state != vehicle_status_s::NAVIGATION_STATE_OFFBOARD ||
	    _status.arming_state != vehicle_status_s::ARMING_STATE_ARMED
		) {
		return;
	}

	if (entered_offboard) {
		// Always reset to POSITION mode on OFFBOARD entry and recapture offset.
		setTrajectoryReaderMode(Mode::POSITION);
		_need_pos_offset = true;
		_pos_offset_valid = false;
		_pos_target = {};
	}

	// POSITION mode steps its smoothers once per new local position. TRAJECTORY mode follows the clock and only needs the
	// latest position (for the start alignment), so it also runs in cycles without a new estimate.
	const bool local_pos_updated = _local_pos_sub.updated();
	vehicle_local_position_s vehicle_local_position{};

	if (!_local_pos_sub.copy(&vehicle_local_position) || vehicle_local_position.timestamp == 0
	    || (!local_pos_updated && _mode != Mode::TRAJECTORY)) {
		return;
	}

	const matrix::Vector3f current_pos{
		vehicle_local_position.x,
		vehicle_local_position.y,
		vehicle_local_position.z
	};

	if (entered_offboard || _need_reset) {
		resetSmoothers(current_pos, _pos_yaw);
	}

	// when mode is POSITION
	if (_mode == Mode::POSITION) {
		if (_need_pos_offset || !_pos_offset_valid) {
			_pos_offset = current_pos;
			_pos_offset_valid = true;
			_need_pos_offset = false;
		}

		const matrix::Vector3f pos_target =
			_pos_offset_valid ? (_pos_offset + _pos_target) : _pos_target;

		goto_setpoint_s goto_sp{};
		goto_sp.position[0] = pos_target(0);
		goto_sp.position[1] = pos_target(1);
		goto_sp.position[2] = pos_target(2);
		goto_sp.flag_control_heading = true;
		goto_sp.heading = _pos_yaw;

		setPositionSmootherLimits(goto_sp);
		setHeadingSmootherLimits(goto_sp);

		const float dt = 0.02f;
		matrix::Vector3f pos = current_pos;
		// Use local copies to roll out the horizon, but advance the real smoothers by 1 step.
		auto pos_tmp = _position_smoothing;
		auto yaw_tmp = _heading_smoothing;
		// iterate for HORIZON length
		for (size_t i = 0; i < MAX_HORIZON; i++) {

			PositionSmoothing::PositionSmoothingSetpoints out{};
			pos_tmp.generateSetpoints(
				pos,
				pos_target,
				{},
				dt,
				false,
				out
			);

			pos = out.position;  // feed forward

			yaw_tmp.update(_pos_yaw, dt);

			_buffer[i].px = out.position(0);
			_buffer[i].py = out.position(1);
			_buffer[i].pz = out.position(2);
			_buffer[i].vx = out.velocity(0);
			_buffer[i].vy = out.velocity(1);
			_buffer[i].vz = out.velocity(2);
			_buffer[i].ax = out.acceleration(0);
			_buffer[i].ay = out.acceleration(1);
			_buffer[i].az = out.acceleration(2);
			_buffer[i].yaw = yaw_tmp.getSmoothedHeading();
			_buffer[i].yawspeed = yaw_tmp.getSmoothedHeadingRate();

			if (i == 0) {
				// advance the real smoothers by one step each Run()
				_position_smoothing = pos_tmp;
				_heading_smoothing = yaw_tmp;
			}
		}

		_buffer_len = MAX_HORIZON;
		publishSetpoint(current_pos);
	}

	// when mode is TRAJECTORY
	if (_mode == Mode::TRAJECTORY) {
		if (!_trajectory_loaded || _loaded_traj_id != _traj_id) {
			if (!loadTrajectoryFile(_traj_id)) {
				return;
			}
		}

		const bool eof_before = _eof;

		if (loadNextHorizon(hrt_absolute_time())) {
			if (_need_traj_offset && _buffer_len > 0) {
				const matrix::Vector3f first_sample{
					_buffer[0].px,
					_buffer[0].py,
					_buffer[0].pz
				};
				// Align the first trajectory sample to the current position.
				_traj_offset = current_pos - first_sample;
				_traj_offset_valid = true;
				_need_traj_offset = false;
			}
			publishSetpoint(current_pos);

			if (!eof_before && _eof && !_trajectory_complete_reported) {
				_trajectory_complete_reported = true;
				PX4_INFO("Trajectory EOF reached");
			}
		}
	}
}

void TrajectoryReader::setTrajectoryReaderMode(Mode mode)
{
	if (mode == _mode) {
		return;
	}

	if (mode == Mode::TRAJECTORY &&
	    (!_trajectory_loaded || _loaded_traj_id != _traj_id) &&
	    !loadTrajectoryFile(_traj_id)) {
		PX4_ERR("Trajectory %u not loaded, staying in POSITION mode", _traj_id);
		_mode = Mode::POSITION;
		_pos_offset_valid = false;
		_need_pos_offset = true;
		return;
	}

	_mode = mode;

	if (_mode == Mode::TRAJECTORY) {
		_buffer_len = 0;
		_cursor = 0;
		_traj_start_time = 0;
		_eof = false;
		_trajectory_complete_reported = false;
		_traj_offset_valid = false;
		_need_traj_offset = true;
		_tracking_run_id++;

		if (_tracking_run_id == 0) {
			_tracking_run_id = 1;
		}
	} else {
		_traj_offset_valid = false;
	}

	if (_mode == Mode::POSITION) {
		_pos_offset_valid = false;
		_need_pos_offset = true;
		_pos_target = {};
	} else {
		_pos_offset_valid = false;
	}
}

void TrajectoryReader::setPositionSmootherLimits(const goto_setpoint_s &goto_setpoint)
{
	// Horizontal constraints
	float max_horizontal_speed = _mpc_xy_cruise;
	float max_horizontal_accel = _mpc_acc_hor;

	if (goto_setpoint.flag_set_max_horizontal_speed
	    && PX4_ISFINITE(goto_setpoint.max_horizontal_speed)) {
		max_horizontal_speed = math::constrain(goto_setpoint.max_horizontal_speed, 0.f,
						       _mpc_xy_cruise);

		// linearly scale horizontal acceleration limit with horizontal speed limit to maintain smoothing dynamic
		// only limit acceleration once within velocity constraints
		if (!_position_smoothing.getCurrentVelocityXY().longerThan(max_horizontal_speed)) {
			const float speed_scale = max_horizontal_speed / _mpc_xy_cruise;
			max_horizontal_accel = math::constrain(_mpc_acc_hor * speed_scale, 0.f, _mpc_acc_hor);
		}
	}

	_position_smoothing.setCruiseSpeed(max_horizontal_speed);
	_position_smoothing.setMaxAccelerationXY(max_horizontal_accel);

	// Vertical constraints
	float vehicle_max_vertical_speed = _mpc_z_v_auto_dn;
	float vehicle_max_vertical_accel = _mpc_acc_down_max;

	if (goto_setpoint.position[2] < _position_smoothing.getCurrentPositionZ()) { // goto higher -> more negative
		vehicle_max_vertical_speed = _mpc_z_v_auto_up;
		vehicle_max_vertical_accel = _mpc_acc_up_max;
	}

	float max_vertical_speed = vehicle_max_vertical_speed;
	float max_vertical_accel = vehicle_max_vertical_accel;

	if (goto_setpoint.flag_set_max_vertical_speed && PX4_ISFINITE(goto_setpoint.max_vertical_speed)) {
		max_vertical_speed = math::constrain(goto_setpoint.max_vertical_speed, 0.f, vehicle_max_vertical_speed);

		// linearly scale vertical acceleration limit with vertical speed limit to maintain smoothing dynamic
		// only limit acceleration once within velocity constraints
		if (fabsf(_position_smoothing.getCurrentVelocityZ()) <= max_vertical_speed) {
			const float speed_scale = max_vertical_speed / vehicle_max_vertical_speed;
			max_vertical_accel = math::constrain(vehicle_max_vertical_accel * speed_scale, 0.f, vehicle_max_vertical_accel);
		}
	}

	_position_smoothing.setMaxVelocityZ(max_vertical_speed);
	_position_smoothing.setMaxAccelerationZ(max_vertical_accel);
}

void TrajectoryReader::setHeadingSmootherLimits(const goto_setpoint_s &goto_setpoint)
{
	float max_heading_rate = _mpc_yawrauto_max;
	float max_heading_accel = _mpc_yawrauto_acc;

	if (goto_setpoint.flag_set_max_heading_rate && PX4_ISFINITE(goto_setpoint.max_heading_rate)) {
		max_heading_rate = math::constrain(goto_setpoint.max_heading_rate, 0.f, _mpc_yawrauto_max);

		// linearly scale heading acceleration limit with heading rate limit to maintain smoothing dynamic
		// only limit acceleration once within velocity constraints
		if (fabsf(_heading_smoothing.getSmoothedHeadingRate()) <= max_heading_rate) {
			const float rate_scale = max_heading_rate / _mpc_yawrauto_max;
			max_heading_accel = math::constrain(_mpc_yawrauto_acc * rate_scale, 0.f, _mpc_yawrauto_acc);
		}
	}

	_heading_smoothing.setMaxHeadingRate(max_heading_rate);
	_heading_smoothing.setMaxHeadingAccel(max_heading_accel);
}

void TrajectoryReader::setPositionModeRef(const matrix::Vector3f &pos, float yaw)
{
	_pos_target = pos;
	_pos_yaw = yaw;
	_need_reset = true;
}

void TrajectoryReader::resetSmoothers(const matrix::Vector3f &pos, float yaw)
{
	_position_smoothing.reset({}, {}, pos);
	_heading_smoothing.reset(yaw, 0.f);
	_need_reset = false;
}

bool TrajectoryReader::setTrajectoryId(uint8_t traj_id)
{
	if (_mode == Mode::TRAJECTORY) {
		PX4_WARN("Switch to POSITION mode before changing trajectory id");
		return false;
	}

	if (traj_id == _traj_id && _trajectory_loaded && _loaded_traj_id == traj_id) {
		return true;
	}

	if (!loadTrajectoryFile(traj_id)) {
		return false;
	}

	_traj_id = traj_id;
	_buffer_len = 0;
	_cursor = 0;
	_traj_start_time = 0;
	_eof = false;
	_trajectory_complete_reported = false;

	return true;
}


int TrajectoryReader::task_spawn(int argc, char *argv[])
{
    TrajectoryReader *instance = new TrajectoryReader();

    if (!instance) {
        PX4_ERR("alloc failed");
        return PX4_ERROR;
    }

    if (!instance->init()) {
        PX4_ERR("init failed");
        delete instance;
        return PX4_ERROR;
    }

    _object.store(instance);
    _task_id = task_id_is_work_queue;

    return PX4_OK;
}

int TrajectoryReader::custom_command(int argc, char *argv[])
{
    if (!is_running()) {
        PX4_WARN("module not running");
        return PX4_ERROR;
    }

    TrajectoryReader *instance = get_instance();

    if (!instance) {
        return PX4_ERROR;
    }

	if (!strcmp(argv[0], "reload")) {
		if (instance->_mode == Mode::TRAJECTORY) {
			PX4_WARN("Switch to POSITION mode before reloading trajectory");
			return PX4_ERROR;
		}

		PX4_INFO("Reloading trajectory");

		if (!instance->loadTrajectoryFile(instance->_traj_id)) {
			return PX4_ERROR;
		}

		instance->_buffer_len = 0;
		instance->_cursor = 0;
		instance->_traj_start_time = 0;
		instance->_eof = false;
		instance->_trajectory_complete_reported = false;
		instance->_traj_offset_valid = false;
		instance->_need_traj_offset = false;

        return PX4_OK;
    }

	if (!strcmp(argv[0], "rewind")) {
		if (instance->_mode == Mode::TRAJECTORY) {
			PX4_WARN("Switch to POSITION mode before rewinding trajectory");
			return PX4_ERROR;
		}

		PX4_INFO("Rewinding trajectory");

		if (!instance->_trajectory_loaded || instance->_loaded_traj_id != instance->_traj_id) {
			if (!instance->loadTrajectoryFile(instance->_traj_id)) {
				return PX4_ERROR;
			}
		}

		instance->_buffer_len = 0;
		instance->_cursor = 0;
		instance->_traj_start_time = 0;
		instance->_eof = false;
		instance->_trajectory_complete_reported = false;
		instance->_traj_offset_valid = false;
		instance->_need_traj_offset = false;

        return PX4_OK;
    }

    if (!strcmp(argv[0], "ref")) {
        if (argc < 5) {
            PX4_ERR("usage: trajectory_reader ref <x> <y> <z> <yaw>");
            return PX4_ERROR;
        }

        float x = strtof(argv[1], nullptr);
        float y = strtof(argv[2], nullptr);
        float z = strtof(argv[3], nullptr);
        const matrix::Vector3f pos_target(x, y, z);
        float yaw = strtof(argv[4], nullptr);

        instance->setPositionModeRef(pos_target, yaw);
        
        PX4_INFO("Position reference set to [%.2f %.2f %.2f] yaw %.2f", (double)x, (double)y, (double)z, (double)yaw);
        return PX4_OK;
    }

    if (!strcmp(argv[0], "set_mode")) {
        if (argc < 2) {
            PX4_ERR("usage: trajectory_reader set_mode <position|trajectory>");
            return PX4_ERROR;
        }

        Mode mode;
        if (!strcmp(argv[1], "position")) {
            mode = Mode::POSITION;
        } else if (!strcmp(argv[1], "trajectory")) {
            mode = Mode::TRAJECTORY;
        } else {
            PX4_ERR("Invalid mode: %s", argv[1]);
            return PX4_ERROR;
        }

        instance->setTrajectoryReaderMode(mode);

		if (instance->_mode != mode) {
			return PX4_ERROR;
		}

        return PX4_OK;
    }

    if (!strcmp(argv[0], "set_traj_id")) {
        if (argc < 2) {
            PX4_ERR("usage: trajectory_reader set_traj_id <trajectory_id_number>");
            return PX4_ERROR;
        }

        char *end = nullptr;
        unsigned long id = strtoul(argv[1], &end, 10);

        if (end == argv[1] || *end != '\0' || id > UINT8_MAX) {
            PX4_ERR("Invalid trajectory id: %s", argv[1]);
            return PX4_ERROR;
        }

        if (!instance->setTrajectoryId(static_cast<uint8_t>(id))) {
            PX4_ERR("Failed to set trajectory id %lu", id);
            return PX4_ERROR;
        }

        PX4_INFO("Trajectory id set to %lu", id);
        return PX4_OK;
    }

    return print_usage("Unknown command");
}

int TrajectoryReader::print_status()
{
    PX4_INFO("Trajectory Reader status:");
    PX4_INFO("  Mode: %s", (_mode == Mode::POSITION) ? "POSITION" : "TRAJECTORY");
    PX4_INFO("  Trajectory ID: %u", _traj_id);
    PX4_INFO("  Loaded: %s", (_trajectory_loaded && _loaded_traj_id == _traj_id) ? "yes" : "no");
    PX4_INFO("  Loaded samples: %u",
             static_cast<unsigned>(_loaded_sample_count));
    PX4_INFO("  Cursor: %u / %u",
             static_cast<unsigned>(_cursor),
             static_cast<unsigned>(_num_samples));
	PX4_INFO("  EOF: %s", _eof ? "yes" : "no");
	PX4_INFO("  Horizon size: %u",
		 static_cast<unsigned>(_buffer_len));
	PX4_INFO("  Tracking run id: %u",
		 static_cast<unsigned>(_tracking_run_id));

    if (_mode == Mode::POSITION) {
        PX4_INFO("  Position target: [%.2f, %.2f, %.2f]", (double)_pos_target(0), (double)_pos_target(1), (double)_pos_target(2));
        PX4_INFO("  Position yaw: %.2f rad", (double)_pos_yaw);
    }

    return PX4_OK;
}

int TrajectoryReader::print_usage(const char *reason)
{
    if (reason) {
        PX4_WARN("%s", reason);
    }

    PRINT_MODULE_DESCRIPTION(
        R"DESCR_STR(
### Description
Streams preprocessed binary trajectory files (.traj) from persistent storage
and publishes multi-step trajectory setpoints via uORB.

Trajectory files are selected using the TRAJ_READ_ID parameter.
)DESCR_STR");

    PRINT_MODULE_USAGE_NAME("trajectory_reader", "template");
    PRINT_MODULE_USAGE_COMMAND("start");
    PRINT_MODULE_USAGE_COMMAND("stop");
    PRINT_MODULE_USAGE_COMMAND("status");

    PRINT_MODULE_USAGE_COMMAND_DESCR("reload",
        "Reload trajectory file and restart from beginning");

    PRINT_MODULE_USAGE_COMMAND_DESCR("rewind",
        "Alias for reload");

    PRINT_MODULE_USAGE_COMMAND_DESCR("ref",
        "Set position reference");
    PRINT_MODULE_USAGE_ARG("<x> <y> <z> <yaw>", "Position coordinates (m), yaw (rad)", true);

    PRINT_MODULE_USAGE_COMMAND_DESCR("set_mode",
        "Set operating mode");
    PRINT_MODULE_USAGE_ARG("<position|trajectory>", "Mode to set", true);

    PRINT_MODULE_USAGE_COMMAND_DESCR("set_traj_id",
        "Set trajectory id to load");
    PRINT_MODULE_USAGE_ARG("<trajectory_id_number>", "Trajectory id (0-255)", true);

    PRINT_MODULE_USAGE_PARAM_INT(
        'i',
        0,
        0,
        255,
        "Trajectory ID to load from storage",
        true
    );

    return PX4_OK;
}

extern "C" __EXPORT int trajectory_reader_main(int argc, char *argv[])
{
    return TrajectoryReader::main(argc, argv);
}
