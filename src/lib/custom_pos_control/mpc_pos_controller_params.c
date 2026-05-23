/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

/**
 * Thrust scaling
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_MIN_THR, 0.5f);
PARAM_DEFINE_FLOAT(MPC_MAX_THR, 2.0f);

/**
 * Max tilt [degree]
 *
 * @min 20
 * @max 70
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_MAX_TILT, 60.0f);

/**
 * Position X state weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_Q_X, 100.0f);

/**
 * Position Y state weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_Q_Y, 100.0f);

/**
 * Position Z state weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_Q_Z, 150.0f);

/**
 * Velocity X state weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_Q_VX, 100.0f);

/**
 * Velocity Y state weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_Q_VY, 100.0f);

/**
 * Velocity Z state weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_Q_VZ, 150.0f);

/**
 * Input accel X weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_R_AX, 30.0f);

/**
 * Input accel Y weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_R_AY, 30.0f);

/**
 * Input accel Z weight
 *
 * @min 0
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_R_AZ, 30.0f);
