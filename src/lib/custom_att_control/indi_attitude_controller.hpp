/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// indi_attitude_controller.hpp
// Incremental nonlinear dynamic inversion (INDI) rate-setpoint corrector

#pragma once

#include "custom_att_controller.hpp"

#include <uORB/topics/vehicle_angular_velocity.h>

#include <px4_platform_common/module_params.h>
#include <px4_platform_common/param.h>
#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>

#include <matrix/matrix/math.hpp>

using namespace time_literals;

class IndiAttitudeController :
    public ModuleParams,
    public CustomAttitudeController
{
public:
    explicit IndiAttitudeController(ModuleParams *parent);

    void computeRateSetpoints(const vehicle_attitude_s &att,
                              const vehicle_attitude_setpoint_s &att_sp,
                              vehicle_rates_setpoint_s &rate_sp) override;

    void parametersUpdate() override;

    void setMeasuredAngularVelocity(const vehicle_angular_velocity_s &rates);
    void setNominalRateSetpoint(const vehicle_rates_setpoint_s &rate_sp);

private:
    void clampRates(matrix::Vector3f &rates) const;

    matrix::Vector3f _rate_p{0.15f, 0.15f, 0.2f};
    matrix::Vector3f _rate_limit{6.f, 6.f, 4.f};
    float _indi_gain{1.f};

    vehicle_rates_setpoint_s _rate_sp_nom{};
    bool _rate_sp_nom_valid{false};

    matrix::Vector3f _rates_meas{0.f, 0.f, 0.f};
    matrix::Vector3f _rates_meas_prev{0.f, 0.f, 0.f};
    bool _rates_valid{false};
    bool _rates_prev_valid{false};
    hrt_abstime _last_rates_time{0};

    hrt_abstime _last_run_time{0};

    DEFINE_PARAMETERS(
        (ParamFloat<px4::params::MC_ROLLRATE_P>) _param_mc_rollrate_p,
        (ParamFloat<px4::params::MC_PITCHRATE_P>) _param_mc_pitchrate_p,
        (ParamFloat<px4::params::MC_YAWRATE_P>) _param_mc_yawrate_p,
        (ParamFloat<px4::params::MC_ROLLRATE_MAX>) _param_mc_rollrate_max,
        (ParamFloat<px4::params::MC_PITCHRATE_MAX>) _param_mc_pitchrate_max,
        (ParamFloat<px4::params::MC_YAWRATE_MAX>) _param_mc_yawrate_max,
        (ParamFloat<px4::params::CST_INDI_GAIN>) _param_cst_indi_gain
    )
};
