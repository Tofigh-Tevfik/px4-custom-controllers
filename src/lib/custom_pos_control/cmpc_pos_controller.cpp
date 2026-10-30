// mpc_pos_controller.cpp
// source of header mpc_pos_controller.hpp
// Assumes PX4 NED frame:
//  - position.z positive down
//  - gravity +Z
//  - thrust acts in -Z body

#include "cmpc_pos_controller.hpp"
#include <lib/mathlib/mathlib.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/log.h>
#include <tinycmpc/tiny_api.hpp>
#include <tinycmpc/tiny_data.hpp>
#include "thrust_cone.hpp"

namespace
{
} // namespace

CMPCPositionController::CMPCPositionController(ModuleParams *parent) :
    ModuleParams(parent)
{
    // forcing parameter update on first run
    parametersUpdate();
    _last_valid_ref_time = hrt_absolute_time();
}

bool CMPCPositionController::ensureSolverInitialized()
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
    }

    return _solver_initialized;
}

void CMPCPositionController::parametersUpdate() {

    ModuleParams::updateParams();

    _min_thrust  = _param_mpc_min_thr.get();
    _max_thrust  = _param_mpc_max_thr.get();

    _max_tilt = _param_mpc_max_tilt.get();
    _thrust_xy_margin = _param_mpc_thr_xy_marg.get();

    _gain_vel_i(0) = _param_mpc_xy_vel_i_acc.get();
    _gain_vel_i(1) = _param_mpc_xy_vel_i_acc.get();
    _gain_vel_i(2) = _param_mpc_z_vel_i_acc.get();

    const float vel_p_xy = _param_mpc_xy_vel_p_acc.get();
    _arw_gain = (PX4_ISFINITE(vel_p_xy) && vel_p_xy > 1e-3f) ? (2.f / vel_p_xy) : 0.f;

    _pos_weights_min(0) = _param_cmpc_x_min.get();
    _pos_weights_min(1) = _param_cmpc_y_min.get();
    _pos_weights_min(2) = _param_cmpc_z_min.get();

    _pos_weights_max(0) = _param_cmpc_x_max.get();
    _pos_weights_max(1) = _param_cmpc_y_max.get();
    _pos_weights_max(2) = _param_cmpc_z_max.get();

    _vel_weights_min(0) = _param_cmpc_vx_min.get();
    _vel_weights_min(1) = _param_cmpc_vy_min.get();
    _vel_weights_min(2) = _param_cmpc_vz_min.get();

    _vel_weights_max(0) = _param_cmpc_vx_max.get();
    _vel_weights_max(1) = _param_cmpc_vy_max.get();
    _vel_weights_max(2) = _param_cmpc_vz_max.get();

    _W0 = _param_cmpc_w0.get();
    _WR = _param_cmpc_wr.get();
    _WL = _param_cmpc_wl.get();
    _WD = _param_cmpc_wd.get();

    setConvSignal();
    _tilt_limit_slew_rate.setSlewRate(0.2f);
}

void CMPCPositionController::computeSetpoints(
    const vehicle_local_position_s& local_pos,
    const multi_trajectory_setpoint_s& multi_ref,
    vehicle_attitude_setpoint_s& att_sp
)
{
    _rate_ref_valid = false;

    if (!ensureSolverInitialized()) {
        return;
    }

    // extracting current position and velocity from odometry uORB topic
    if (!tiny_solver.work || !tiny_solver.solution || !tiny_solver.cache || !tiny_solver.settings) {
        PX4_ERR("tinympc solver pointers are invalid");
        return;
    }

    if (!PX4_ISFINITE(local_pos.x) || !PX4_ISFINITE(local_pos.y) || !PX4_ISFINITE(local_pos.z) ||
        !PX4_ISFINITE(local_pos.vx) || !PX4_ISFINITE(local_pos.vy) || !PX4_ISFINITE(local_pos.vz)) {
        return;
    }

    tiny_VectorNx x0(TINYMPC_NX);
    x0(0) = local_pos.x;
    x0(1) = local_pos.y;
    x0(2) = local_pos.z;
    x0(3) = local_pos.vx;
    x0(4) = local_pos.vy;
    x0(5) = local_pos.vz;

    if (tiny_set_x0(&tiny_solver, x0) != 0) {
        return;
    }

    if (tiny_solver.settings->check_termination <= 0) {
        tiny_solver.settings->check_termination = 1;
    }

    if (_solver_max_iter > 0) {
        tiny_solver.settings->max_iter = _solver_max_iter;

    } else if (tiny_solver.settings->max_iter <= 0) {
        tiny_solver.settings->max_iter = 50;
    }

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
        _hover_position = matrix::Vector3f(local_pos.x,
                                           local_pos.y,
                                           local_pos.z);
        _hover_yaw = local_pos.heading;
    }

    _was_hover_active = _hover_fallback_active;

    
    matrix::Vector3f a_ref;
    matrix::Vector3f v_ref;
    float psi_ref;
    float psidot_ref;

    setCMPCSetpoints(local_pos, multi_ref, psi_ref, psidot_ref, a_ref, v_ref);
    setCMPCWeights(multi_ref);

    // stage weights in the quadratic cost:
    // - CMPC_RIC_FULL = 1: the infinite-horizon terms (terminal P_inf, K_inf, ADMM cache) are recomputed from the mean
    //   stage weights over the horizon; otherwise they stay the nominal cache;
    // - CMPC_FHR_EN = 1: finite-horizon Riccati pass over Q_stage from that P_inf (stage gains); otherwise the stage
    //   weights enter only the linear cost term, as before.
    const bool full_riccati = (_param_cmpc_ric_full.get() == 1);

    if (full_riccati || _param_cmpc_fhr_en.get() == 1 || tiny_solver.cache->full_riccati_active) {
        perf_begin(_fhr_perf);
        tiny_update_terminal_riccati(&tiny_solver, full_riccati ? 1 : 0);

        if (_param_cmpc_fhr_en.get() == 1) {
            tiny_update_stage_riccati(&tiny_solver);

        } else {
            tiny_solver.cache->use_stage_gains = 0;
        }

        perf_end(_fhr_perf);

    } else {
        tiny_solver.cache->use_stage_gains = 0;
    }

    // tilt limit of this cycle (slewed toward MPC_MAX_TILT); the cone and the 4-stage mapping use the same value
    float dt_s = (PX4_ISFINITE(_dt_s_accum) && _dt_s_accum > 0.f) ? _dt_s_accum :
                 ((PX4_ISFINITE(_dt_s) && _dt_s > 0.f) ? _dt_s : 0.01f);
    _dt_s_accum = 0.f;
    const float max_tilt_rad_target = _max_tilt * M_PI_F / 180.0f;

    if (!_tilt_limit_slew_initialized) {
        _tilt_limit_slew_rate.setForcedValue(max_tilt_rad_target);
        _tilt_limit_slew_initialized = true;
    }

    const float max_tilt_rad = _tilt_limit_slew_rate.update(max_tilt_rad_target, dt_s);

    // input constraint: thrust cone on the total acceleration u_k + a_ref,k (MPC_CONE_EN = 1) or the old per-axis box on u
    const bool cone_en = (_param_mpc_cone_en.get() == 1);
    const thrust_cone::Limits cone = thrust_cone::makeLimits(max_tilt_rad, _min_thrust, _max_thrust);
    tiny_solver.settings->en_input_cone = cone_en ? 1 : 0;
    tiny_solver.settings->en_input_bound = cone_en ? 0 : 1;
    tiny_solver.work->cone_mu = cone.mu;
    tiny_solver.work->cone_tmin = cone.t_min;
    tiny_solver.work->cone_fmax = cone.f_max;
    tiny_solver.work->cone_active_node0 = 0;
    tiny_solver.work->cone_active_nodes = 0;

    // solve tinyMPC
    // const hrt_abstime solve_start = hrt_absolute_time();
    const int exitflag = tiny_solve(&tiny_solver);
    // const hrt_abstime solve_time_us = hrt_absolute_time() - solve_start;
    (void)exitflag;
    _last_solver_iter = tiny_solver.work ? static_cast<int>(tiny_solver.work->iter) : -1;

    // static hrt_abstime last_log_time{0};
    // if (last_log_time == 0 || hrt_elapsed_time(&last_log_time) >= 1000000) {
    //     const int iter = tiny_solver.work ? tiny_solver.work->iter : -1;
    //     PX4_INFO("pos_cmpc: iter=%d solve_time_us=%llu",
    //              iter, static_cast<unsigned long long>(solve_time_us));
    //     last_log_time = hrt_absolute_time();
    // }

    // command: cone -> the projected slack z_0 + a_ref,0, which lies in the envelope even when ADMM stops at the
    // iteration limit; box -> the primal u_0 + a_ref,0 as before
    matrix::Vector3f a_des;
    const tiny_MatrixNuNhm1 &u_out = cone_en ? tiny_solver.solution->u : tiny_solver.work->u;

    if (PX4_ISFINITE(static_cast<float>(u_out(0, 0))) &&
        PX4_ISFINITE(static_cast<float>(u_out(1, 0))) &&
        PX4_ISFINITE(static_cast<float>(u_out(2, 0)))) {
        a_des(0) = static_cast<float>(u_out(0, 0));
        a_des(1) = static_cast<float>(u_out(1, 0));
        a_des(2) = static_cast<float>(u_out(2, 0));
    } else {
        return;
    }

    if (PX4_ISFINITE(a_ref(0)) &&
        PX4_ISFINITE(a_ref(1)) &&
        PX4_ISFINITE(a_ref(2))) {

        a_des += a_ref;
    }

    _acc_sp = a_des;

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
    const bool tilt_limited = T_h > -T_z * tan_max_tilt;
    if (tilt_limited) {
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
    matrix::Vector3f x_c_des(cosf(psi_ref), sinf(psi_ref), 0.f);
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

    // rotation-rate reference of the desired thrust direction for the attitude MPC (flatness_rate_reference.hpp)
    _rate_ref_valid = _jerk_ref_valid && flatness::thrustDirectionRate(_jerk_ref, z_b_des, T_mag, tilt_limited,
                          max_tilt_rad, math::radians(_param_mpc_rref_tbrk.get()), _rate_ref);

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

int CMPCPositionController::solverMaxIterations() const
{
    return tiny_solver.settings ? static_cast<int>(tiny_solver.settings->max_iter) : -1;
}

bool CMPCPositionController::getRateReference(matrix::Vector3f &rate_ref) const
{
    if (!_rate_ref_valid) {
        return false;
    }

    rate_ref = _rate_ref;
    return true;
}

void CMPCPositionController::setHoverThrust(float hover_thrust)
{
    const float new_hover_thrust = math::constrain(hover_thrust, 0.1f, 0.9f);

    _hover_thrust = new_hover_thrust;
    _hover_thrust_valid = true;
}

void CMPCPositionController::setDt(const float dt)
{
    if (PX4_ISFINITE(dt)) {
        const float dt_c = math::constrain(dt, 0.001f, 0.05f);
        _dt_s = dt_c;
        _dt_s_accum = math::constrain(_dt_s_accum + dt_c, 0.0f, 0.5f);
    }
}

void CMPCPositionController::setCMPCSetpoints(const vehicle_local_position_s &local_pos,
                                            const multi_trajectory_setpoint_s& multi_ref,
                                            float& psi,
                                            float& psidot,
                                            matrix::Vector3f &a_ff,
                                            matrix::Vector3f &v_ref) {
    tiny_MatrixNxNh Xref{};
    _jerk_ref_valid = false;
    const matrix::Vector3f hold_position = _hover_fallback_active ?
                                            _hover_position :
                                            matrix::Vector3f(local_pos.x, local_pos.y, local_pos.z);
    const float hold_yaw = PX4_ISFINITE(local_pos.heading) ? local_pos.heading : _hover_yaw;

    auto set_hold_reference = [&]() {
        for (uint8_t k = 0; k < horizon; k++) {
            Xref(0, k) = hold_position(0);
            Xref(1, k) = hold_position(1);
            Xref(2, k) = hold_position(2);
            Xref(3, k) = HOVER_VEL;
            Xref(4, k) = HOVER_VEL;
            Xref(5, k) = HOVER_VEL;
        }

        psi = hold_yaw;
        psidot = HOVER_YAW_RATE;
        a_ff = matrix::Vector3f(HOVER_ACCEL, HOVER_ACCEL, HOVER_ACCEL);
        v_ref = matrix::Vector3f(HOVER_VEL, HOVER_VEL, HOVER_VEL);
        tiny_solver.work->a_off.setZero();
    };

    if (_hover_fallback_active || !multi_ref.valid || multi_ref.horizon_length < 1) {
        set_hold_reference();
        tiny_set_x_ref(&tiny_solver, Xref);
        return;
    }

    const uint8_t Nref = math::min(multi_ref.horizon_length, horizon);
    uint8_t valid_count = 0;

    // Fill finite states only.
    for (uint8_t k = 0; k < Nref; k++) {
        const float px = multi_ref.position_x[k];
        const float py = multi_ref.position_y[k];
        const float pz = multi_ref.position_z[k];
        const float vx = multi_ref.velocity_x[k];
        const float vy = multi_ref.velocity_y[k];
        const float vz = multi_ref.velocity_z[k];

        if (!PX4_ISFINITE(px) || !PX4_ISFINITE(py) || !PX4_ISFINITE(pz) ||
            !PX4_ISFINITE(vx) || !PX4_ISFINITE(vy) || !PX4_ISFINITE(vz)) {
            break;
        }

        Xref(0, k) = px;
        Xref(1, k) = py;
        Xref(2, k) = pz;
        Xref(3, k) = vx;
        Xref(4, k) = vy;
        Xref(5, k) = vz;
        valid_count++;
    }

    if (valid_count == 0) {
        set_hold_reference();
        tiny_set_x_ref(&tiny_solver, Xref);
        return;
    }

    // Padding with last valid state.
    for (uint8_t k = valid_count; k < horizon; k++) {
        Xref.col(k) = Xref.col(valid_count - 1);
    }

    // If the whole horizon is effectively a fixed point (typical at trajectory EOF),
    // force zero velocity/accel feedforward to prevent drift from stale terminal samples.
    bool fixed_point_horizon = true;
    constexpr float pos_eps = 0.02f; // 2 cm

    for (uint8_t k = 1; k < valid_count; k++) {
        if (fabsf(Xref(0, k) - Xref(0, 0)) > pos_eps ||
            fabsf(Xref(1, k) - Xref(1, 0)) > pos_eps ||
            fabsf(Xref(2, k) - Xref(2, 0)) > pos_eps) {
            fixed_point_horizon = false;
            break;
        }
    }

    if (fixed_point_horizon) {
        for (uint8_t k = 0; k < horizon; k++) {
            Xref(3, k) = 0.f;
            Xref(4, k) = 0.f;
            Xref(5, k) = 0.f;
        }
    }

    psi = PX4_ISFINITE(multi_ref.yaw[0]) ? multi_ref.yaw[0] : hold_yaw;
    psidot = fixed_point_horizon ? 0.f : (PX4_ISFINITE(multi_ref.yawspeed[0]) ? multi_ref.yawspeed[0] : 0.f);

    if (fixed_point_horizon ||
        !PX4_ISFINITE(multi_ref.accel_x[0]) ||
        !PX4_ISFINITE(multi_ref.accel_y[0]) ||
        !PX4_ISFINITE(multi_ref.accel_z[0])) {
        a_ff = matrix::Vector3f(0.f, 0.f, 0.f);

    } else {
        a_ff = matrix::Vector3f(multi_ref.accel_x[0], multi_ref.accel_y[0], multi_ref.accel_z[0]);
        _jerk_ref_valid = _jerk_est.update(multi_ref, a_ff, _param_mpc_rref_jsmth.get() == 1, _jerk_ref);
    }

    // cone offsets: the reference acceleration of every input node (zero when the feedforward is zero)
    tiny_solver.work->a_off.setZero();

    if (!fixed_point_horizon && PX4_ISFINITE(multi_ref.accel_x[0]) && PX4_ISFINITE(multi_ref.accel_y[0]) &&
        PX4_ISFINITE(multi_ref.accel_z[0])) {
        for (uint8_t k = 0; k < horizon - 1; k++) {
            const bool have = (k < valid_count) && PX4_ISFINITE(multi_ref.accel_x[k]) &&
                              PX4_ISFINITE(multi_ref.accel_y[k]) && PX4_ISFINITE(multi_ref.accel_z[k]);

            if (k == 0) {
                tiny_solver.work->a_off(0, 0) = a_ff(0);
                tiny_solver.work->a_off(1, 0) = a_ff(1);
                tiny_solver.work->a_off(2, 0) = a_ff(2);

            } else if (have) {
                tiny_solver.work->a_off(0, k) = multi_ref.accel_x[k];
                tiny_solver.work->a_off(1, k) = multi_ref.accel_y[k];
                tiny_solver.work->a_off(2, k) = multi_ref.accel_z[k];

            } else {
                tiny_solver.work->a_off.col(k) = tiny_solver.work->a_off.col(k - 1);
            }
        }
    }

    if (fixed_point_horizon ||
        !PX4_ISFINITE(multi_ref.velocity_x[0]) ||
        !PX4_ISFINITE(multi_ref.velocity_y[0]) ||
        !PX4_ISFINITE(multi_ref.velocity_z[0])) {
        v_ref = matrix::Vector3f(0.f, 0.f, 0.f);
    } else {
        v_ref = matrix::Vector3f(multi_ref.velocity_x[0], multi_ref.velocity_y[0], multi_ref.velocity_z[0]);
    }

    tiny_set_x_ref(&tiny_solver, Xref);
}

void CMPCPositionController::setCMPCWeights(const multi_trajectory_setpoint_s& multi_ref) {
    (void)multi_ref;

    if (!tiny_solver.work) {
        return;
    }

    constexpr int kHorizon = static_cast<int>(horizon);
    constexpr int kConvLen = 2 * kHorizon - 1;
    constexpr float kEps = 1e-6f;

    tiny_MatrixNxNh q_weights{};
    q_weights.setZero();

    const tiny_MatrixNxNh &xref = tiny_solver.work->Xref;

    for (int state = 0; state < TINYMPC_NX; ++state) {
        matrix::Vector<float, horizon> comp{};
        comp.setZero();

        for (int k = 0; k < kHorizon - 1; ++k) {
            comp(k) = fabsf(static_cast<float>(xref(state, k + 1) - xref(state, k)));
        }

        if (kHorizon > 1) {
            comp(kHorizon - 1) = comp(kHorizon - 2);
        }

        matrix::Vector<float, kConvLen> conv_result{};
        conv_result.setZero();

        for (int i = 0; i < kHorizon; ++i) {
            for (int j = 0; j < kHorizon; ++j) {
                conv_result(i + j) += comp(i) * conv_signal(j);
            }
        }

        matrix::Vector<float, horizon> downsampled{};
        downsampled.setZero();

        for (int k = 0; k < kHorizon; ++k) {
            // Map [0, 2N-2] -> [0, N-1] with fixed decimation.
            const int idx = (kHorizon > 1) ? (2 * k) : 0;
            downsampled(k) = conv_result(idx);
        }

        float ds_min = downsampled(0);
        float ds_max = downsampled(0);

        for (int k = 1; k < kHorizon; ++k) {
            ds_min = fminf(ds_min, downsampled(k));
            ds_max = fmaxf(ds_max, downsampled(k));
        }

        const int axis = (state < NUM_POS_VEL_STATES) ? state : (state - NUM_POS_VEL_STATES);
        float w_min = (state < NUM_POS_VEL_STATES) ? _pos_weights_min(axis) : _vel_weights_min(axis);
        float w_max = (state < NUM_POS_VEL_STATES) ? _pos_weights_max(axis) : _vel_weights_max(axis);

        if (w_max < w_min) {
            const float tmp = w_min;
            w_min = w_max;
            w_max = tmp;
        }

        const float denom = ds_max - ds_min;

        for (int k = 0; k < kHorizon; ++k) {
            float normalized = 0.f;

            if (denom > kEps) {
                normalized = (downsampled(k) - ds_min) / denom;
            }

            q_weights(state, k) = w_min + normalized * (w_max - w_min);
        }
    }

    if (tiny_set_state_weights_horizon(&tiny_solver, q_weights) != 0) {
        PX4_ERR("Failed to set CMPC horizon weights");
    }
}

void CMPCPositionController::setConvSignal() {
    constexpr int kHorizon = static_cast<int>(horizon);
    conv_signal.setZero();

    int wr = _WR;
    int wl = _WL;
    int wd = _WD;

    if (wr < 0) {
        wr = 0;
    }

    if (wl < 0) {
        wl = 0;
    }

    if (wd < 0) {
        wd = 0;
    }

    if (wr > kHorizon) {
        wr = kHorizon;
    }

    if (wr + wd > kHorizon) {
        wd = kHorizon - wr;
    }

    if (wr + wl + wd > kHorizon) {
        wl = kHorizon - wr - wd;
    }

    int idx = 0;

    if (wr == 1) {
        conv_signal(idx++) = 1.f;

    } else if (wr > 1) {
        for (int i = 0; i < wr && idx < kHorizon; ++i) {
            conv_signal(idx++) = static_cast<float>(i) / static_cast<float>(wr - 1);
        }
    }

    for (int i = 0; i < wl && idx < kHorizon; ++i) {
        conv_signal(idx++) = 1.f;
    }

    if (wd == 1) {
        if (idx < kHorizon) {
            conv_signal(idx++) = 0.f;
        }

    } else if (wd > 1) {
        for (int i = 0; i < wd && idx < kHorizon; ++i) {
            conv_signal(idx++) = 1.f - static_cast<float>(i) / static_cast<float>(wd - 1);
        }
    }

    int shift = _W0 % kHorizon;

    if (shift < 0) {
        shift += kHorizon;
    }

    if (shift != 0) {
        matrix::Vector<float, horizon> shifted{};
        shifted.setZero();

        for (int i = 0; i < kHorizon; ++i) {
            shifted((i + shift) % kHorizon) = conv_signal(i);
        }

        conv_signal = shifted;
    }
}
