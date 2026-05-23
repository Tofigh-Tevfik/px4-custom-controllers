/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

/**
 * Attitude MPC state weight for quaternion X
 *
 * @min 0
 * @group MPC_ATT
 */
PARAM_DEFINE_FLOAT(MPC_ATT_Q_X, 600.0f);

/**
 * Attitude MPC state weight for quaternion Y
 *
 * @min 0
 * @group MPC_ATT
 */
PARAM_DEFINE_FLOAT(MPC_ATT_Q_Y, 600.0f);

/**
 * Attitude MPC state weight for quaternion Z (yaw)
 *
 * @min 0
 * @group MPC_ATT
 */
PARAM_DEFINE_FLOAT(MPC_ATT_Q_Z, 30.0f);
