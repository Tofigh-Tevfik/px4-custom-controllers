/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// dfbc_attitude_controller.cpp
// source of header dfbc_attitude_controller.hpp
// Assumes PX4 NED frame:
//  - position.z positive down
//  - gravity +Z
//  - thrust acts in -Z body

#include "dfbc_attitude_controller.hpp"
#include <lib/mathlib/mathlib.h>
#include <drivers/drv_hrt.h>

namespace
{
constexpr float k_default_dt_s = 0.01f;
constexpr float k_min_dt_s = 0.001f;
constexpr float k_max_dt_s = 0.05f;
constexpr float k_min_quat_norm = 1e-6f;
constexpr float k_jerk_lpf_hz = 10.0f;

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
} // namespace

DfbcAttitudeController::DfbcAttitudeController(ModuleParams *parent) :
    ModuleParams(parent)
{
    // forcing parameter update on first run
    parametersUpdate();
    _last_valid_ref_time = hrt_absolute_time();
    _last_jerk_update_time = _last_valid_ref_time;
}

void DfbcAttitudeController::parametersUpdate() {

    ModuleParams::updateParams();

    K_r(0) = _param_dfbc_kr_x.get();
    K_r(1) = _param_dfbc_kr_y.get();
    K_r(2) = _param_dfbc_kr_z.get();

    K_v(0) = _param_dfbc_kv_x.get();
    K_v(1) = _param_dfbc_kv_y.get();
    K_v(2) = _param_dfbc_kv_z.get();

    K_q(0) = _param_dfbc_kq_x.get();
    K_q(1) = _param_dfbc_kq_y.get();
    K_q(2) = _param_dfbc_kq_z.get();

    _w_min = _param_dfbc_w_min.get();
    _w_max = _param_dfbc_w_max.get();

    _min_thrust  = _param_dfbc_min_thr.get();
    _max_thrust  = _param_dfbc_max_thr.get();

    _max_tilt = _param_dfbc_max_tilt.get();
    _thrust_xy_margin = _param_mpc_thr_xy_marg.get();

    _gain_vel_i(0) = _param_mpc_xy_vel_i_acc.get();
    _gain_vel_i(1) = _param_mpc_xy_vel_i_acc.get();
    _gain_vel_i(2) = _param_mpc_z_vel_i_acc.get();

    const float vel_p_xy = _param_mpc_xy_vel_p_acc.get();
    _arw_gain = (PX4_ISFINITE(vel_p_xy) && vel_p_xy > 1e-3f) ? (2.f / vel_p_xy) : 0.f;

    _mc_rate_limit(0) = math::radians(_param_mc_rollrate_max.get());
    _mc_rate_limit(1) = math::radians(_param_mc_pitchrate_max.get());
    _mc_rate_limit(2) = math::radians(_param_mc_yawrate_max.get());

    _yaw_weight = _param_mc_yaw_weight.get();

    _tilt_limit_slew_rate.setSlewRate(0.2f);
}

void DfbcAttitudeController::computeSetpoints(
    const vehicle_local_position_s& local_pos,
    const multi_trajectory_setpoint_s& multi_ref,
    vehicle_attitude_setpoint_s& att_sp
)
{
    // extracting current position and velocity from odometry uORB topic
    matrix::Vector3f r(local_pos.x,
                       local_pos.y,
                       local_pos.z);

    matrix::Vector3f v(local_pos.vx,
                       local_pos.vy,
                       local_pos.vz);

    // if referenc is not valid or does not have enough length
    // hover at current location
    const hrt_abstime now = hrt_absolute_time();

    bool ref_valid = multi_ref.valid && multi_ref.horizon_length >= 1;

    // if hover thrust is not estimated return.
    if (!_hover_thrust_valid) {
        return;
    }

    // if reference is not valid and a valid one is not sent within 200_ms -> hover
    // update ref validity
    if (ref_valid) {
        _last_valid_ref_time = now;
    }

    const bool timeout = (now - _last_valid_ref_time) > REF_TIMEOUT_US;
    _hover_fallback_active = timeout;

    // latch hover on entry
    if (_hover_fallback_active && !_was_hover_active) {
        _hover_position = r;
        _hover_yaw = local_pos.heading;
    }

    _was_hover_active = _hover_fallback_active;


    matrix::Vector3f r_ref;
    matrix::Vector3f v_ref;
    matrix::Vector3f a_ref;
    float psi_ref;
    float psidot_ref;


    if (_hover_fallback_active) {

        r_ref = _hover_position;
        v_ref = matrix::Vector3f(HOVER_VEL, HOVER_VEL, HOVER_VEL);
        a_ref = matrix::Vector3f(HOVER_ACCEL, HOVER_ACCEL, HOVER_ACCEL);

        psi_ref = _hover_yaw;
        psidot_ref = HOVER_YAW_RATE;

    } else {

        r_ref = {
            multi_ref.position_x[0],
            multi_ref.position_y[0],
            multi_ref.position_z[0]
        };

        v_ref = {
            multi_ref.velocity_x[0],
            multi_ref.velocity_y[0],
            multi_ref.velocity_z[0]
        };

        a_ref = {
            multi_ref.accel_x[0],
            multi_ref.accel_y[0],
            multi_ref.accel_z[0]
        };

        psi_ref = multi_ref.yaw[0];
        psidot_ref = multi_ref.yawspeed[0];
    }

    _accel_ref = a_ref;
    jerkEstimator();


    matrix::Vector3f a_des =
        K_r.emult(r_ref - r) +
        K_v.emult(v_ref - v) +
        a_ref;

    _acc_sp = a_des;

    float dt_s = (PX4_ISFINITE(_dt_s_accum) && _dt_s_accum > 0.f) ? _dt_s_accum :
                 ((PX4_ISFINITE(_dt_s) && _dt_s > 0.f) ? _dt_s : 0.01f);
    _dt_s_accum = 0.f;
    const float max_tilt_rad_target = _max_tilt * M_PI_F / 180.0f;

    if (!_tilt_limit_slew_initialized) {
        _tilt_limit_slew_rate.setForcedValue(max_tilt_rad_target);
        _tilt_limit_slew_initialized = true;
    }

    const float max_tilt_rad = _tilt_limit_slew_rate.update(max_tilt_rad_target, dt_s);

    // 1. clamping vertical accel to prevent flip
    const float min_vertical_accel = _min_thrust * _gravity;
    const float max_a_des_z = _gravity - min_vertical_accel; // NED frame (Down-positive gravity)
    a_des(2) = fminf(a_des(2), max_a_des_z);

    // Thrust vector
    matrix::Vector3f T_vec = (a_des - _g_vec);

    // 2. limit tilt
    const float tan_max_tilt = tanf(max_tilt_rad);
    const float T_h = sqrtf(T_vec(0) * T_vec(0) + T_vec(1) * T_vec(1));
    const float T_z = T_vec(2);
    if (T_h > -T_z * tan_max_tilt) {
        const float T_h_limited = -T_z * tan_max_tilt;
        if (T_h > 1e-8f) {
            const float scale = T_h_limited / T_h;
            T_vec(0) *= scale;
            T_vec(1) *= scale;
        }
    }

    float T_mag = T_vec.norm();
    T_mag = fmaxf(T_mag, 1e-6f); // prevent division by 0

    // 3. enforce minimum thrust
    const float min_T_mag = _gravity * _min_thrust;
    if (T_mag < min_T_mag) {
        const float scale = min_T_mag / T_mag;
        T_vec *= scale;
        T_mag = min_T_mag;
    }

    // 4. vertical-priority thrust allocation with XY margin and max thrust
    const float max_T_mag = _gravity * _max_thrust;
    const float xy_margin = fmaxf(_thrust_xy_margin, 0.f) * _gravity;
    const matrix::Vector2f T_xy(T_vec(0), T_vec(1));
    const float T_xy_norm = T_xy.norm();
    const float allocated_xy = fminf(T_xy_norm, xy_margin);

    float thrust_z_max_sq = max_T_mag * max_T_mag - allocated_xy * allocated_xy;
    if (thrust_z_max_sq < 0.f) {
        thrust_z_max_sq = 0.f;
    }

    const float T_z_max = -sqrtf(thrust_z_max_sq);
    if (T_vec(2) < T_z_max) {
        T_vec(2) = T_z_max;
    }

    float thrust_max_xy_sq = max_T_mag * max_T_mag - T_vec(2) * T_vec(2);
    if (thrust_max_xy_sq < 0.f) {
        thrust_max_xy_sq = 0.f;
    }

    const float thrust_max_xy = sqrtf(thrust_max_xy_sq);
    if (T_xy_norm > thrust_max_xy && T_xy_norm > 1e-6f) {
        const float scale = thrust_max_xy / T_xy_norm;
        T_vec(0) *= scale;
        T_vec(1) *= scale;
    }

    T_mag = fmaxf(T_vec.norm(), 1e-6f);

    // desired body z axis
    matrix::Vector3f z_b_des = -T_vec / T_mag;
    // desired body y axis
    matrix::Vector3f x_c_des(cosf(psi_ref), sin(psi_ref), 0.f);
    matrix::Vector3f y_b_des = z_b_des.cross(x_c_des);

    // if x_c_des becomes paraller with z_b_des
    // then we have singularity
    // to avoid
    if (y_b_des.norm_squared() < 1e-6f) {
        y_b_des = matrix::Vector3f(0.f, 1.f, 0.f);
    }
    y_b_des.normalize();
    // desired body x axis
    matrix::Vector3f x_b_des = y_b_des.cross(z_b_des);
    // desired rotation matrix
    matrix::Matrix3f R_des;
    R_des.setCol(0, x_b_des);
    R_des.setCol(1, y_b_des);
    R_des.setCol(2, z_b_des);

    matrix::Quatf q_des(R_des);

    // setpoints
    att_sp = {}; // zeroing the struct
    att_sp.timestamp = now;

    // assigning quaternions
    q_des.copyTo(att_sp.q_d);

    // assigining yaw speed
    att_sp.yaw_sp_move_rate = psidot_ref;
    // assigning thrust
    const float thrust_norm = T_mag / _gravity;
    float thrust_cmd = - thrust_norm * _hover_thrust; // NED frame: thrust_body[2] negative = upward thrust
    att_sp.thrust_body[0] = 0.f;
    att_sp.thrust_body[1] = 0.f;
    att_sp.thrust_body[2] = thrust_cmd;
}

void DfbcAttitudeController::jerkEstimator()
{
    const hrt_abstime now = hrt_absolute_time();

    if (!_jerk_estimator_initialized) {
        _accel_ref_prev = _accel_ref;
        _jerk_ref_filtered.zero();
        _last_jerk_update_time = now;
        _jerk_estimator_initialized = true;
        return;
    }

    float dt = k_default_dt_s;

    if (now > _last_jerk_update_time) {
        dt = math::constrain(static_cast<float>(now - _last_jerk_update_time) * 1e-6f, k_min_dt_s, k_max_dt_s);
    }

    _last_jerk_update_time = now;

    if (!finiteVector3(_accel_ref) || !finiteVector3(_accel_ref_prev)) {
        _accel_ref_prev = _accel_ref;
        _jerk_ref_filtered.zero();
        return;
    }

    const matrix::Vector3f jerk_raw = (_accel_ref - _accel_ref_prev) / dt;
    _accel_ref_prev = _accel_ref;

    // low pass over jerk
    const float tau = 1.f / (2.f * M_PI_F * k_jerk_lpf_hz);
    const float alpha = dt / (tau + dt);
    _jerk_ref_filtered += alpha * (jerk_raw - _jerk_ref_filtered);
}

void DfbcAttitudeController::setHoverThrust(float hover_thrust)
{
    const float new_hover_thrust = math::constrain(hover_thrust, 0.1f, 0.9f);

    _hover_thrust = new_hover_thrust;
    _hover_thrust_valid = true;
}

void DfbcAttitudeController::setDt(const float dt)
{
    if (PX4_ISFINITE(dt)) {
        const float dt_c = math::constrain(dt, 0.001f, 0.05f);
        _dt_s = dt_c;
        _dt_s_accum = math::constrain(_dt_s_accum + dt_c, 0.0f, 0.5f);
    }
}

void DfbcAttitudeController::computeRateSetpoints(const vehicle_attitude_s& att,
                                                  const vehicle_attitude_setpoint_s& att_sp,
                                                  vehicle_rates_setpoint_s& rate_sp)
{
    const hrt_abstime now = hrt_absolute_time();

    rate_sp = {};
    rate_sp.timestamp = now;
    rate_sp.thrust_body[0] = PX4_ISFINITE(att_sp.thrust_body[0]) ? att_sp.thrust_body[0] : 0.f;
    rate_sp.thrust_body[1] = PX4_ISFINITE(att_sp.thrust_body[1]) ? att_sp.thrust_body[1] : 0.f;
    rate_sp.thrust_body[2] = PX4_ISFINITE(att_sp.thrust_body[2]) ? att_sp.thrust_body[2] : 0.f;
    rate_sp.reset_integral = false;

    if (!finiteQuaternion(att.q) || !finiteQuaternion(att_sp.q_d)) {
        return;
    }

    const matrix::Quatf q_current = normalizedQuaternion(att.q);
    matrix::Quatf q_des = normalizedQuaternion(att_sp.q_d);

    if (finiteQuaternion(att_sp.q_d)) {
        q_des = applyYawWeight(q_current, q_des, _yaw_weight);
    }

    if (q_des.dot(q_current) < 0.f) {
        q_des *= -1.f;
    }

    const matrix::Dcmf R(q_current);
    const matrix::Dcmf R_d(q_des);

    const matrix::Vector3f x_b = R.col(0);
    const matrix::Vector3f y_b = R.col(1);
    const matrix::Vector3f z_b = R.col(2);

    float thrust_accel = 0.f;

    if (_hover_thrust_valid && _hover_thrust > 1e-5f && PX4_ISFINITE(att_sp.thrust_body[2])) {
        thrust_accel = fabsf((-att_sp.thrust_body[2]) * _gravity / _hover_thrust);
    }

    thrust_accel = fmaxf(thrust_accel, 1e-3f);

    const float Tdot = _jerk_ref_filtered.dot(z_b);
    const matrix::Vector3f h_w = (_jerk_ref_filtered - Tdot * z_b) / thrust_accel;

    const float yaw_rate_ref = PX4_ISFINITE(att_sp.yaw_sp_move_rate) ? att_sp.yaw_sp_move_rate : 0.f;
    const matrix::Vector3f yaw_rate_world(0.f, 0.f, yaw_rate_ref);

    matrix::Vector3f w_ref;
    w_ref(0) = -h_w.dot(y_b);
    w_ref(1) = h_w.dot(x_b);
    w_ref(2) = yaw_rate_world.dot(z_b);

    const matrix::Matrix3f R_err = R.transpose() * R_d;
    matrix::Quatf q_e(R_err);
    q_e.canonicalize();

    const float qew = q_e(0);
    const float qex = q_e(1);
    const float qey = q_e(2);
    const float qez = q_e(3);

    matrix::Vector3f q_e_red(0.f, 0.f, 0.f);
    matrix::Vector3f q_e_yaw(0.f, 0.f, 0.f);

    const float den = sqrtf(qew * qew + qez * qez);

    if (den > 1e-6f) {
        const float inv_den = 1.f / den;
        q_e_red(0) = (qew * qex - qey * qez) * inv_den;
        q_e_red(1) = (qew * qey + qex * qez) * inv_den;
        q_e_yaw(2) = qez * inv_den;
    }

    matrix::Vector3f q_rate_term;
    q_rate_term(0) = K_q(0) * q_e_red(0);
    q_rate_term(1) = K_q(1) * q_e_red(1);
    q_rate_term(2) = K_q(2) * math::signNoZero(qew) * q_e_yaw(2);

    matrix::Vector3f rates_cmd = q_rate_term + w_ref;

    const float w_low = fminf(_w_min, _w_max);
    const float w_high = fmaxf(_w_min, _w_max);

    for (int axis = 0; axis < 3; axis++) {
        rates_cmd(axis) = math::constrain(rates_cmd(axis), w_low, w_high);

        const float rate_limit = _mc_rate_limit(axis);
        if (PX4_ISFINITE(rate_limit) && rate_limit > 0.f) {
            rates_cmd(axis) = math::constrain(rates_cmd(axis), -rate_limit, rate_limit);
        }
    }

    if (!finiteVector3(rates_cmd)) {
        return;
    }

    rate_sp.roll = rates_cmd(0);
    rate_sp.pitch = rates_cmd(1);
    rate_sp.yaw = rates_cmd(2);
}
