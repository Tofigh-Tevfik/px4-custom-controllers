/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

#include "indi_attitude_controller.hpp"

#include <lib/mathlib/mathlib.h>

namespace
{
constexpr float k_default_dt_s = 0.01f;
constexpr float k_min_dt_s = 0.001f;
constexpr float k_max_dt_s = 0.05f;
constexpr hrt_abstime k_rates_timeout = 200_ms;

bool finiteVector3(const matrix::Vector3f &v)
{
    return PX4_ISFINITE(v(0)) && PX4_ISFINITE(v(1)) && PX4_ISFINITE(v(2));
}
} // namespace

IndiAttitudeController::IndiAttitudeController(ModuleParams *parent) :
    ModuleParams(parent)
{
    parametersUpdate();
}

void IndiAttitudeController::parametersUpdate()
{
    ModuleParams::updateParams();

    _rate_p(0) = _param_mc_rollrate_p.get();
    _rate_p(1) = _param_mc_pitchrate_p.get();
    _rate_p(2) = _param_mc_yawrate_p.get();

    _rate_limit(0) = math::radians(_param_mc_rollrate_max.get());
    _rate_limit(1) = math::radians(_param_mc_pitchrate_max.get());
    _rate_limit(2) = math::radians(_param_mc_yawrate_max.get());

    _indi_gain = math::constrain(_param_cst_indi_gain.get(), 0.f, 5.f);
}

void IndiAttitudeController::setMeasuredAngularVelocity(const vehicle_angular_velocity_s &rates)
{
    if (PX4_ISFINITE(rates.xyz[0]) && PX4_ISFINITE(rates.xyz[1]) && PX4_ISFINITE(rates.xyz[2])) {
        _rates_meas = matrix::Vector3f(rates.xyz[0], rates.xyz[1], rates.xyz[2]);
        _rates_valid = true;
        _last_rates_time = rates.timestamp;
    } else {
        _rates_valid = false;
    }
}

void IndiAttitudeController::setNominalRateSetpoint(const vehicle_rates_setpoint_s &rate_sp)
{
    _rate_sp_nom = rate_sp;
    _rate_sp_nom_valid = true;
}

void IndiAttitudeController::clampRates(matrix::Vector3f &rates) const
{
    for (int axis = 0; axis < 3; axis++) {
        float limit = _rate_limit(axis);

        if (!PX4_ISFINITE(limit) || limit < 0.1f) {
            limit = 0.1f;
        }

        rates(axis) = math::constrain(rates(axis), -limit, limit);
    }
}

void IndiAttitudeController::computeRateSetpoints(const vehicle_attitude_s &att,
                                                  const vehicle_attitude_setpoint_s &att_sp,
                                                  vehicle_rates_setpoint_s &rate_sp)
{
    (void)att;
    (void)att_sp;

    const hrt_abstime now = hrt_absolute_time();

    rate_sp = {};
    rate_sp.timestamp = now;

    if (!_rate_sp_nom_valid) {
        return;
    }

    rate_sp = _rate_sp_nom;
    rate_sp.timestamp = now;

    const matrix::Vector3f w_nom(rate_sp.roll, rate_sp.pitch, rate_sp.yaw);

    if (!finiteVector3(w_nom)) {
        return;
    }

    const bool rates_fresh = _rates_valid && (_last_rates_time != 0) &&
                             (hrt_elapsed_time(&_last_rates_time) <= k_rates_timeout);

    if (!rates_fresh) {
        return;
    }

    float dt = k_default_dt_s;

    if (_last_run_time > 0 && now > _last_run_time) {
        dt = math::constrain(static_cast<float>(now - _last_run_time) * 1e-6f, k_min_dt_s, k_max_dt_s);
    }

    _last_run_time = now;

    if (!_rates_prev_valid) {
        _rates_meas_prev = _rates_meas;
        _rates_prev_valid = true;
        return;
    }

    const matrix::Vector3f w_meas = _rates_meas;
    const matrix::Vector3f w_dot_meas = (w_meas - _rates_meas_prev) / dt;
    _rates_meas_prev = w_meas;

    const matrix::Vector3f w_dot_des = _rate_p.emult(w_nom - w_meas);
    matrix::Vector3f w_cmd = w_nom + (w_dot_des - w_dot_meas) * (dt * _indi_gain);

    if (!finiteVector3(w_cmd)) {
        return;
    }

    clampRates(w_cmd);

    rate_sp.roll = w_cmd(0);
    rate_sp.pitch = w_cmd(1);
    rate_sp.yaw = w_cmd(2);
}
