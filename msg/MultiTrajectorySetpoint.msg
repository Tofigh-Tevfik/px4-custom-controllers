# Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

# multi_trajectory_setpoint.msg
uint64 timestamp                # time since boot
uint8 MAX_HORIZON = 20          # Const for array size; tune based on MPC needs (keep small for efficiency)

float32[20] position_x # Array of x positions (NaN for unused)
float32[20] position_y
float32[20] position_z
float32[20] velocity_x # Similar for vel, acc
float32[20] velocity_y
float32[20] velocity_z
float32[20] accel_x
float32[20] accel_y
float32[20] accel_z
float32[20] yaw        # Yaw angles
float32[20] yawspeed  # Yaw rates

uint8 horizon_length            # Actual used length (<= MAX_HORIZON)
bool valid                      # Validation flag
