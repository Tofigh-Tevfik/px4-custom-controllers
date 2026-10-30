/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 ****************************************************************************/

#include <containers/LockGuard.hpp>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <parameters/param.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/tracking_log_sample.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <unistd.h>

using namespace time_literals;

namespace
{
static constexpr px4::wq_config_t tracking_collector_wq{
	"wq:tracking_collector",
	px4::wq_configurations::trajectory_reader.stacksize,
	px4::wq_configurations::trajectory_reader.relative_priority
};

static constexpr px4::wq_config_t tracking_logger_wq{
	"wq:tracking_logger",
	px4::wq_configurations::lp_default.stacksize,
	px4::wq_configurations::lp_default.relative_priority
};
}

class TrackingLogger :
	public ModuleBase<TrackingLogger>,
	public px4::ScheduledWorkItem
{
public:
	TrackingLogger();
	~TrackingLogger() override;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

private:
	struct PendingSample {
		tracking_log_sample_s sample{};
		bool indi_enabled{false};
	};

	struct PositionSample {
		hrt_abstime timestamp{0};
		float x{0.f};
		float y{0.f};
		float z{0.f};
	};

	struct BatterySample {
		hrt_abstime timestamp{0};
		float voltage_v{NAN};
		float current_a{NAN};
	};

	struct CompletedRow {
		hrt_abstime timestamp{0};
		hrt_abstime setpoint_timestamp{0};
		hrt_abstime actual_timestamp{0};
		hrt_abstime battery_timestamp{0};
		uint32_t run_id{0};
		uint8_t traj_id{0};
		int32_t controller_type{0};
		bool indi_enabled{false};
		float ref_position[3]{};
		float actual_position[3]{};
		float battery_voltage_v{NAN};
		float battery_current_a{NAN};
	};

	class WriterWorkItem : public px4::ScheduledWorkItem
	{
	public:
		explicit WriterWorkItem(TrackingLogger &parent);

	private:
		void Run() override;

		TrackingLogger &_parent;
	};

	static constexpr size_t MAX_PENDING_SAMPLES{512};
	static constexpr size_t MAX_POSITION_HISTORY{512};
	static constexpr size_t MAX_BATTERY_HISTORY{64};
	static constexpr size_t PREFERRED_COMPLETED_ROWS{1024};
	static constexpr size_t MIN_COMPLETED_ROWS{1024};
	static constexpr unsigned MAX_WRITE_ROWS_PER_RUN{32};
	static constexpr size_t WRITE_BUFFER_SIZE{1024};

	void Run() override;
	void writerRun();

	void updateIndiGain();
	void updateArmingState();
	void resetCollectorSession();
	void drainSubscriptions();
	void storePosition(const vehicle_local_position_s &local_pos);
	void storeBattery(const battery_status_s &battery_status);
	void enqueuePendingSample(const tracking_log_sample_s &sample);
	void processPendingSamples(bool force);
	bool allocateCompletedRows();
	bool enqueueCompletedRow(const CompletedRow &row);
	bool peekCompletedRow(CompletedRow &row);
	bool popCompletedRow(CompletedRow &row);
	size_t completedRowQueueSize();
	bool completedRowQueueEmpty();
	void clearCompletedRowsLocked();
	void requestWriterReset();
	void requestWriterClose();
	bool consumeWriterResetRequest();
	bool writerCloseRequested();
	void clearWriterCloseRequest();

	bool openSession(hrt_abstime timestamp);
	bool moveFileDescriptorAboveStdio();
	void closeSession();
	void failSession(const char *reason);
	bool writeCompletedRows();
	bool writeAll(const char *data, size_t len);
	bool lookupPosition(hrt_abstime target_timestamp, bool force, PositionSample &position) const;
	bool lookupBattery(hrt_abstime target_timestamp, BatterySample &battery) const;
	bool indiEnabled() const;
	const char *controllerTypeToString(int32_t controller_type, bool with_indi) const;

	uORB::Subscription _sample_sub{ORB_ID(tracking_log_sample)};
	uORB::Subscription _local_pos_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	PendingSample _pending[MAX_PENDING_SAMPLES]{};
	size_t _pending_head{0};
	size_t _pending_size{0};

	PositionSample _position_history[MAX_POSITION_HISTORY]{};
	size_t _position_history_next{0};
	size_t _position_history_size{0};

	BatterySample _battery_history[MAX_BATTERY_HISTORY]{};
	size_t _battery_history_next{0};
	size_t _battery_history_size{0};

	CompletedRow *_completed_rows{nullptr};
	size_t _completed_capacity{0};
	size_t _completed_head{0};
	size_t _completed_size{0};
	size_t _completed_high_water{0};
	bool _writer_reset_requested{false};
	bool _writer_close_requested{false};

	pthread_mutex_t _completed_mutex{};
	bool _mutex_initialized{false};

	WriterWorkItem _writer;

	vehicle_status_s _status{};
	bool _armed{false};
	bool _close_when_empty{false};
	bool _session_failed{false};
	int _fd{-1};
	hrt_abstime _session_start{0};
	uint32_t _tracking_samples_collected{0};
	uint32_t _rows_completed{0};
	uint32_t _written_rows{0};
	uint32_t _pending_overflows{0};
	uint32_t _row_queue_overflows{0};
	param_t _cst_indi_gain_param{PARAM_INVALID};
	float _cst_indi_gain{0.f};
};

TrackingLogger::WriterWorkItem::WriterWorkItem(TrackingLogger &parent) :
	ScheduledWorkItem("tracking_logger_writer", tracking_logger_wq),
	_parent(parent)
{
}

void TrackingLogger::WriterWorkItem::Run()
{
	_parent.writerRun();
}

TrackingLogger::TrackingLogger() :
	ScheduledWorkItem(MODULE_NAME, tracking_collector_wq),
	_writer(*this)
{
	if (pthread_mutex_init(&_completed_mutex, nullptr) == 0) {
		_mutex_initialized = true;

	} else {
		PX4_ERR("tracking_logger mutex init failed");
	}
}

TrackingLogger::~TrackingLogger()
{
	ScheduleClear();
	_writer.ScheduleClear();
	closeSession();
	free(_completed_rows);
	_completed_rows = nullptr;
	_completed_capacity = 0;

	if (_mutex_initialized) {
		pthread_mutex_destroy(&_completed_mutex);
	}
}

bool TrackingLogger::init()
{
	if (!_mutex_initialized) {
		return false;
	}

	if (!allocateCompletedRows()) {
		return false;
	}

	updateIndiGain();
	ScheduleOnInterval(10_ms);
	_writer.ScheduleOnInterval(20_ms);
	return true;
}

void TrackingLogger::Run()
{
	if (should_exit()) {
		ScheduleClear();
		_writer.ScheduleClear();
		exit_and_cleanup();
		return;
	}

	if (_parameter_update_sub.updated()) {
		parameter_update_s update{};
		_parameter_update_sub.copy(&update);
		updateIndiGain();
	}

	updateArmingState();
	drainSubscriptions();
	processPendingSamples(_close_when_empty);

	if (_close_when_empty && _pending_size == 0) {
		requestWriterClose();
		_close_when_empty = false;
	}
}

void TrackingLogger::writerRun()
{
	if (should_exit()) {
		_writer.ScheduleClear();
		return;
	}

	if (consumeWriterResetRequest()) {
		closeSession();
		_session_failed = false;
	}

	if (!_session_failed && _fd < 0) {
		CompletedRow first_row{};

		if (peekCompletedRow(first_row) && !openSession(first_row.timestamp)) {
			return;
		}
	}

	if (!_session_failed && _fd >= 0) {
		writeCompletedRows();
	}

	if (writerCloseRequested() && completedRowQueueEmpty()) {
		closeSession();
		clearWriterCloseRequest();
	}

	if (!_session_failed && !completedRowQueueEmpty()) {
		_writer.ScheduleDelayed(1_ms);
	}
}

void TrackingLogger::updateIndiGain()
{
	if (_cst_indi_gain_param == PARAM_INVALID) {
		_cst_indi_gain_param = param_find("CST_INDI_GAIN");
	}

	if (_cst_indi_gain_param != PARAM_INVALID) {
		float value = 0.f;

		if (param_get(_cst_indi_gain_param, &value) == PX4_OK) {
			_cst_indi_gain = value;
		}
	}
}

void TrackingLogger::updateArmingState()
{
	if (_vehicle_status_sub.update(&_status)) {
		const bool armed = (_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);

		if (armed && !_armed) {
			resetCollectorSession();
			requestWriterReset();
		}

		if (!armed && _armed) {
			_close_when_empty = true;
		}

		_armed = armed;
	}
}

void TrackingLogger::resetCollectorSession()
{
	_pending_head = 0;
	_pending_size = 0;
	_position_history_next = 0;
	_position_history_size = 0;
	_battery_history_next = 0;
	_battery_history_size = 0;
	_tracking_samples_collected = 0;
	_rows_completed = 0;
	_pending_overflows = 0;
	_row_queue_overflows = 0;
	_completed_high_water = 0;
	_close_when_empty = false;
}

void TrackingLogger::drainSubscriptions()
{
	vehicle_local_position_s local_pos{};

	while (_local_pos_sub.update(&local_pos)) {
		storePosition(local_pos);
	}

	battery_status_s battery_status{};

	while (_battery_status_sub.update(&battery_status)) {
		storeBattery(battery_status);
	}

	tracking_log_sample_s sample{};

	while (_sample_sub.update(&sample)) {
		if (!_armed || _close_when_empty) {
			continue;
		}

		_tracking_samples_collected++;
		enqueuePendingSample(sample);
	}
}

void TrackingLogger::storePosition(const vehicle_local_position_s &local_pos)
{
	if (!local_pos.xy_valid || !local_pos.z_valid) {
		return;
	}

	PositionSample &sample = _position_history[_position_history_next];
	sample.timestamp = (local_pos.timestamp_sample > 0) ? local_pos.timestamp_sample : local_pos.timestamp;
	sample.x = local_pos.x;
	sample.y = local_pos.y;
	sample.z = local_pos.z;

	_position_history_next = (_position_history_next + 1) % MAX_POSITION_HISTORY;

	if (_position_history_size < MAX_POSITION_HISTORY) {
		_position_history_size++;
	}
}

void TrackingLogger::storeBattery(const battery_status_s &battery_status)
{
	if (!battery_status.connected) {
		return;
	}

	BatterySample &sample = _battery_history[_battery_history_next];
	sample.timestamp = battery_status.timestamp;
	sample.voltage_v = battery_status.voltage_v;
	sample.current_a = battery_status.current_a;

	_battery_history_next = (_battery_history_next + 1) % MAX_BATTERY_HISTORY;

	if (_battery_history_size < MAX_BATTERY_HISTORY) {
		_battery_history_size++;
	}
}

void TrackingLogger::enqueuePendingSample(const tracking_log_sample_s &sample)
{
	if (_pending_size >= MAX_PENDING_SAMPLES) {
		_pending_head = (_pending_head + 1) % MAX_PENDING_SAMPLES;
		_pending_size--;
		_pending_overflows++;

		if ((_pending_overflows % 100U) == 1U) {
			PX4_WARN("tracking_logger pending queue full, dropping old samples");
		}
	}

	const size_t write_index = (_pending_head + _pending_size) % MAX_PENDING_SAMPLES;
	_pending[write_index].sample = sample;
	_pending[write_index].indi_enabled = indiEnabled();
	_pending_size++;
}

void TrackingLogger::processPendingSamples(bool force)
{
	const hrt_abstime now = hrt_absolute_time();

	while (_pending_size > 0) {
		const PendingSample &pending = _pending[_pending_head];
		const tracking_log_sample_s &sample = pending.sample;
		// compare the reference with the vehicle position at the same instant
		const hrt_abstime target_timestamp = sample.setpoint_timestamp;

		if (!force && now < target_timestamp) {
			break;
		}

		PositionSample position{};

		if (!lookupPosition(target_timestamp, force, position)) {
			break;
		}

		BatterySample battery{};
		lookupBattery(target_timestamp, battery);

		CompletedRow row{};
		row.timestamp = sample.timestamp;
		row.setpoint_timestamp = sample.setpoint_timestamp;
		row.actual_timestamp = position.timestamp;
		row.battery_timestamp = battery.timestamp;
		row.run_id = sample.run_id;
		row.traj_id = sample.traj_id;
		row.controller_type = sample.controller_type;
		row.indi_enabled = pending.indi_enabled;
		row.ref_position[0] = sample.ref_position[0];
		row.ref_position[1] = sample.ref_position[1];
		row.ref_position[2] = sample.ref_position[2];
		row.actual_position[0] = position.x;
		row.actual_position[1] = position.y;
		row.actual_position[2] = position.z;
		row.battery_voltage_v = battery.voltage_v;
		row.battery_current_a = battery.current_a;

		enqueueCompletedRow(row);
		_rows_completed++;

		_pending_head = (_pending_head + 1) % MAX_PENDING_SAMPLES;
		_pending_size--;
	}
}

bool TrackingLogger::allocateCompletedRows()
{
	if (_completed_rows != nullptr) {
		return true;
	}

	for (size_t capacity = PREFERRED_COMPLETED_ROWS; capacity >= MIN_COMPLETED_ROWS; capacity /= 2) {
		_completed_rows = reinterpret_cast<CompletedRow *>(malloc(capacity * sizeof(CompletedRow)));

		if (_completed_rows != nullptr) {
			_completed_capacity = capacity;
			PX4_INFO("tracking_logger row queue: %u rows", static_cast<unsigned>(_completed_capacity));
			return true;
		}

		if (capacity == MIN_COMPLETED_ROWS) {
			break;
		}
	}

	PX4_ERR("tracking_logger row queue allocation failed");
	return false;
}

bool TrackingLogger::enqueueCompletedRow(const CompletedRow &row)
{
	if (!_mutex_initialized || _completed_rows == nullptr || _completed_capacity == 0) {
		return false;
	}

	bool overflowed = false;

	{
		LockGuard lock(_completed_mutex);

		if (_completed_size >= _completed_capacity) {
			_completed_head = (_completed_head + 1) % _completed_capacity;
			_completed_size--;
			_row_queue_overflows++;
			overflowed = true;
		}

		const size_t write_index = (_completed_head + _completed_size) % _completed_capacity;
		_completed_rows[write_index] = row;
		_completed_size++;

		if (_completed_size > _completed_high_water) {
			_completed_high_water = _completed_size;
		}
	}

	if (overflowed && ((_row_queue_overflows % 100U) == 1U)) {
		PX4_WARN("tracking_logger row queue full, dropping old rows");
	}

	_writer.ScheduleNow();
	return true;
}

bool TrackingLogger::peekCompletedRow(CompletedRow &row)
{
	if (!_mutex_initialized || _completed_rows == nullptr || _completed_capacity == 0) {
		return false;
	}

	LockGuard lock(_completed_mutex);

	if (_completed_size == 0) {
		return false;
	}

	row = _completed_rows[_completed_head];
	return true;
}

bool TrackingLogger::popCompletedRow(CompletedRow &row)
{
	if (!_mutex_initialized || _completed_rows == nullptr || _completed_capacity == 0) {
		return false;
	}

	LockGuard lock(_completed_mutex);

	if (_completed_size == 0) {
		return false;
	}

	row = _completed_rows[_completed_head];
	_completed_head = (_completed_head + 1) % _completed_capacity;
	_completed_size--;
	return true;
}

size_t TrackingLogger::completedRowQueueSize()
{
	if (!_mutex_initialized) {
		return 0;
	}

	LockGuard lock(_completed_mutex);
	return _completed_size;
}

bool TrackingLogger::completedRowQueueEmpty()
{
	return completedRowQueueSize() == 0;
}

void TrackingLogger::clearCompletedRowsLocked()
{
	_completed_head = 0;
	_completed_size = 0;
}

void TrackingLogger::requestWriterReset()
{
	if (!_mutex_initialized) {
		return;
	}

	{
		LockGuard lock(_completed_mutex);
		clearCompletedRowsLocked();
		_completed_high_water = 0;
		_writer_reset_requested = true;
		_writer_close_requested = false;
	}

	_writer.ScheduleNow();
}

void TrackingLogger::requestWriterClose()
{
	if (!_mutex_initialized) {
		return;
	}

	{
		LockGuard lock(_completed_mutex);
		_writer_close_requested = true;
	}

	_writer.ScheduleNow();
}

bool TrackingLogger::consumeWriterResetRequest()
{
	if (!_mutex_initialized) {
		return false;
	}

	LockGuard lock(_completed_mutex);
	const bool reset_requested = _writer_reset_requested;
	_writer_reset_requested = false;
	return reset_requested;
}

bool TrackingLogger::writerCloseRequested()
{
	if (!_mutex_initialized) {
		return false;
	}

	LockGuard lock(_completed_mutex);
	return _writer_close_requested;
}

void TrackingLogger::clearWriterCloseRequest()
{
	if (!_mutex_initialized) {
		return;
	}

	LockGuard lock(_completed_mutex);
	_writer_close_requested = false;
}

bool TrackingLogger::openSession(hrt_abstime timestamp)
{
	constexpr mode_t dir_mode = S_IRWXU | S_IRWXG | S_IRWXO;
	constexpr char log_dir[] = PX4_STORAGEDIR "/tracking_logs";

	if (mkdir(log_dir, dir_mode) != 0 && errno != EEXIST) {
		PX4_ERR("tracking_logger mkdir failed: %s (%d: %s)", log_dir, errno, strerror(errno));
		_session_failed = true;
		return false;
	}

	char path[192];
	snprintf(path, sizeof(path),
		 PX4_STORAGEDIR "/tracking_logs/session_%llx.csv",
		 static_cast<unsigned long long>(timestamp));

	_fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, PX4_O_MODE_666);

	if (_fd < 0) {
		PX4_ERR("tracking_logger open failed: %s (%d: %s)", path, errno, strerror(errno));
		_session_failed = true;
		return false;
	}

	if (!moveFileDescriptorAboveStdio()) {
		failSession("fd setup failed");
		return false;
	}

	const char *header = "timestamp_us,setpoint_timestamp_us,actual_timestamp_us,battery_timestamp_us,traj_id,run_id,ref_x,ref_y,ref_z,pos_x,pos_y,pos_z,battery_voltage_v,battery_current_a,controller\n";

	if (!writeAll(header, strlen(header))) {
		failSession("header write failed");
		return false;
	}

	_session_start = timestamp;
	_written_rows = 0;
	_session_failed = false;
	PX4_INFO("tracking_logger started: %s", path);
	return true;
}

bool TrackingLogger::moveFileDescriptorAboveStdio()
{
	if (_fd > STDERR_FILENO) {
		return true;
	}

	const int new_fd = fcntl(_fd, F_DUPFD, STDERR_FILENO + 1);

	if (new_fd < 0) {
		PX4_ERR("tracking_logger fd duplicate failed (%d: %s)", errno, strerror(errno));
		return false;
	}

	close(_fd);
	_fd = new_fd;
	return true;
}

void TrackingLogger::closeSession()
{
	if (_fd >= 0) {
		close(_fd);
		_fd = -1;
		PX4_INFO("tracking_logger closed (%u written, %u collected, %u completed, %u pending_drop, %u row_drop)",
			 static_cast<unsigned>(_written_rows),
			 static_cast<unsigned>(_tracking_samples_collected),
			 static_cast<unsigned>(_rows_completed),
			 static_cast<unsigned>(_pending_overflows),
			 static_cast<unsigned>(_row_queue_overflows));
	}

	_session_start = 0;
}

void TrackingLogger::failSession(const char *reason)
{
	PX4_ERR("tracking_logger %s", reason);

	if (_fd >= 0) {
		close(_fd);
		_fd = -1;
	}

	if (_mutex_initialized) {
		LockGuard lock(_completed_mutex);
		clearCompletedRowsLocked();
		_writer_close_requested = false;
	}

	_session_failed = true;
}

bool TrackingLogger::writeCompletedRows()
{
	if (_fd < 0) {
		return false;
	}

	char write_buffer[WRITE_BUFFER_SIZE];
	size_t write_buffer_len = 0;
	unsigned write_buffer_rows = 0;
	unsigned rows_processed = 0;

	while (rows_processed < MAX_WRITE_ROWS_PER_RUN) {
		CompletedRow row{};

		if (!popCompletedRow(row)) {
			break;
		}

		char line[320];
		const int line_len = snprintf(line, sizeof(line),
					      "%llu,%llu,%llu,%llu,%u,%u,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n",
					      static_cast<unsigned long long>(row.timestamp),
					      static_cast<unsigned long long>(row.setpoint_timestamp),
					      static_cast<unsigned long long>(row.actual_timestamp),
					      static_cast<unsigned long long>(row.battery_timestamp),
					      static_cast<unsigned>(row.traj_id),
					      static_cast<unsigned>(row.run_id),
					      static_cast<double>(row.ref_position[0]),
					      static_cast<double>(row.ref_position[1]),
					      static_cast<double>(row.ref_position[2]),
					      static_cast<double>(row.actual_position[0]),
					      static_cast<double>(row.actual_position[1]),
					      static_cast<double>(row.actual_position[2]),
					      static_cast<double>(row.battery_voltage_v),
					      static_cast<double>(row.battery_current_a),
					      controllerTypeToString(row.controller_type, row.indi_enabled));

		if (line_len <= 0 || line_len >= static_cast<int>(sizeof(line))) {
			failSession("row format failed");
			return false;
		}

		const size_t line_size = static_cast<size_t>(line_len);

		if (write_buffer_len > 0 && (write_buffer_len + line_size) > sizeof(write_buffer)) {
			if (!writeAll(write_buffer, write_buffer_len)) {
				failSession("row batch write failed");
				return false;
			}

			_written_rows += write_buffer_rows;
			write_buffer_len = 0;
			write_buffer_rows = 0;
		}

		if (line_size > sizeof(write_buffer)) {
			if (!writeAll(line, line_size)) {
				failSession("row write failed");
				return false;
			}

			_written_rows++;

		} else {
			memcpy(write_buffer + write_buffer_len, line, line_size);
			write_buffer_len += line_size;
			write_buffer_rows++;
		}

		rows_processed++;
	}

	if (write_buffer_len > 0) {
		if (!writeAll(write_buffer, write_buffer_len)) {
			failSession("row batch write failed");
			return false;
		}

		_written_rows += write_buffer_rows;
	}

	return true;
}

bool TrackingLogger::writeAll(const char *data, size_t len)
{
	size_t written = 0;

	while (written < len) {
		const ssize_t ret = write(_fd, data + written, len - written);

		if (ret <= 0) {
			PX4_ERR("tracking_logger write failed (%d: %s)", errno, strerror(errno));
			return false;
		}

		written += static_cast<size_t>(ret);
	}

	return true;
}

bool TrackingLogger::lookupPosition(hrt_abstime target_timestamp, bool force, PositionSample &position) const
{
	if (_position_history_size == 0) {
		return false;
	}

	// Find the samples bracketing target_timestamp and interpolate linearly between them.
	// A sample waits until a position at or after its timestamp exists (normally one estimator update, < 10 ms);
	// when forced (session end) the latest position is used instead.
	const PositionSample *before = nullptr;
	const PositionSample *after = nullptr;

	for (size_t i = 0; i < _position_history_size; ++i) {
		const PositionSample &candidate = _position_history[i];

		if (candidate.timestamp <= target_timestamp) {
			if (before == nullptr || candidate.timestamp > before->timestamp) {
				before = &candidate;
			}

		} else if (after == nullptr || candidate.timestamp < after->timestamp) {
			after = &candidate;
		}
	}

	if (before != nullptr && before->timestamp == target_timestamp) {
		position = *before;
		return true;
	}

	if (before != nullptr && after != nullptr) {
		const float alpha = static_cast<float>(target_timestamp - before->timestamp)
				    / static_cast<float>(after->timestamp - before->timestamp);
		position.timestamp = target_timestamp;
		position.x = before->x + alpha * (after->x - before->x);
		position.y = before->y + alpha * (after->y - before->y);
		position.z = before->z + alpha * (after->z - before->z);
		return true;
	}

	if (after != nullptr) {
		// target is older than the stored history: use the oldest available sample after it
		position = *after;
		return true;
	}

	if (force && before != nullptr) {
		position = *before;
		return true;
	}

	return false;
}

bool TrackingLogger::lookupBattery(hrt_abstime target_timestamp, BatterySample &battery) const
{
	if (_battery_history_size == 0) {
		return false;
	}

	bool found = false;
	hrt_abstime best_delta = UINT64_MAX;

	for (size_t i = 0; i < _battery_history_size; ++i) {
		const BatterySample &candidate = _battery_history[i];
		const hrt_abstime delta = (candidate.timestamp >= target_timestamp) ?
					  (candidate.timestamp - target_timestamp) :
					  (target_timestamp - candidate.timestamp);

		if (!found || delta < best_delta) {
			battery = candidate;
			best_delta = delta;
			found = true;
		}
	}

	return found;
}

bool TrackingLogger::indiEnabled() const
{
	return PX4_ISFINITE(_cst_indi_gain) && fabsf(_cst_indi_gain) > 1e-6f;
}

const char *TrackingLogger::controllerTypeToString(int32_t controller_type, bool with_indi) const
{
	switch (controller_type) {
	case 1:
		return with_indi ? "dfbc+indi" : "dfbc";

	case 2:
		return with_indi ? "mpc+indi" : "mpc";

	case 3:
		return with_indi ? "cmpc+indi" : "cmpc";

	case 4:
		return "px4_default";

	case 0:
	default:
		return "none";
	}
}

int TrackingLogger::task_spawn(int argc, char *argv[])
{
	TrackingLogger *instance = new TrackingLogger();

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

int TrackingLogger::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int TrackingLogger::print_status()
{
	PX4_INFO("Tracking Logger status:");
	PX4_INFO("  Armed: %s", _armed ? "yes" : "no");
	PX4_INFO("  CSV open: %s", (_fd >= 0) ? "yes" : "no");
	PX4_INFO("  Session failed: %s", _session_failed ? "yes" : "no");
	PX4_INFO("  Pending samples: %u", static_cast<unsigned>(_pending_size));
	PX4_INFO("  Position history: %u", static_cast<unsigned>(_position_history_size));
	PX4_INFO("  Battery history: %u", static_cast<unsigned>(_battery_history_size));
	PX4_INFO("  Completed row capacity: %u", static_cast<unsigned>(_completed_capacity));
	PX4_INFO("  Completed row queue: %u", static_cast<unsigned>(completedRowQueueSize()));
	PX4_INFO("  Completed row high water: %u", static_cast<unsigned>(_completed_high_water));
	PX4_INFO("  Tracking samples collected: %u", static_cast<unsigned>(_tracking_samples_collected));
	PX4_INFO("  Rows completed: %u", static_cast<unsigned>(_rows_completed));
	PX4_INFO("  Rows written: %u", static_cast<unsigned>(_written_rows));
	PX4_INFO("  Pending overflows: %u", static_cast<unsigned>(_pending_overflows));
	PX4_INFO("  Row queue overflows: %u", static_cast<unsigned>(_row_queue_overflows));
	return PX4_OK;
}

int TrackingLogger::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Asynchronous CSV writer for custom trajectory tracking logs.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("tracking_logger", "system");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return PX4_OK;
}

extern "C" __EXPORT int tracking_logger_main(int argc, char *argv[])
{
	return TrackingLogger::main(argc, argv);
}
