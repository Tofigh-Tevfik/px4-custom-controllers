/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// custom_att_controller.hpp
// a base clas that the future attitude controllers will derive from
// eg. DFBC, MPC, ...
// computeRateSetpoints(...) method will be overriden to implement the desired control algorithm.

#pragma once

// uORB messages
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>

class CustomAttitudeController {
public:
    virtual ~CustomAttitudeController() = default;

    virtual void computeRateSetpoints(const vehicle_attitude_s& att,
                                      const vehicle_attitude_setpoint_s& att_sp,
                                      vehicle_rates_setpoint_s& rate_sp) = 0;

    virtual void parametersUpdate() = 0;
};
