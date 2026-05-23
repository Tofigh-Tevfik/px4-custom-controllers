/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// custom_pos_controller.hpp
// a base class that the future control classes will derive from
// eg. DFBC, MPC, ...
// computeSetpoints(...) method will be overriden to implement the desired control algorithm.

#pragma once

// uORB messages
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/multi_trajectory_setpoint.h>

class CustomPosController {
public:
    virtual ~CustomPosController() = default;

    virtual void computeSetpoints(const vehicle_local_position_s& local_pos,
                                  const multi_trajectory_setpoint_s& multi_ref,
                                  vehicle_attitude_setpoint_s& att_sp) = 0;

    // Optional: DFBC can override this, MPC/CMPC can keep the default no-op.
    virtual void computeRateSetpoints(const vehicle_attitude_s&,
                                      const vehicle_attitude_setpoint_s&,
                                      vehicle_rates_setpoint_s&) {}

    virtual void parametersUpdate() = 0;

    virtual void setHoverThrust(const float hover_thrust) = 0;

    // Optional: pass controller dt for internal rate limiting/slew
    virtual void setDt(const float) {}
};
