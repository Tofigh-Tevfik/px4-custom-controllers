# Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

# Tracking sample emitted by trajectory_reader for asynchronous CSV logging.

uint8 ORB_QUEUE_LENGTH = 255

uint64 timestamp
uint64 setpoint_timestamp

uint32 run_id
uint8 traj_id
int32 controller_type

float32[3] ref_position
