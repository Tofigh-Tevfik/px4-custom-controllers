/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// dfbc_attitude_controller_params.c

/**
 * Position gains
 * @group DFBC
 */
PARAM_DEFINE_FLOAT(DFBC_KR_X, 3.2f);
PARAM_DEFINE_FLOAT(DFBC_KR_Y, 3.2f);
PARAM_DEFINE_FLOAT(DFBC_KR_Z, 3.2f);

/**
 * Velocity gains
 * @group DFBC
 */
PARAM_DEFINE_FLOAT(DFBC_KV_X, 2.1f);
PARAM_DEFINE_FLOAT(DFBC_KV_Y, 2.1f);
PARAM_DEFINE_FLOAT(DFBC_KV_Z, 2.1f);

/**
 * Attitude gains
 * @group DFBC
 */
PARAM_DEFINE_FLOAT(DFBC_KQ_X, 13.1f);
PARAM_DEFINE_FLOAT(DFBC_KQ_Y, 13.1f);
PARAM_DEFINE_FLOAT(DFBC_KQ_Z, 3.1f);

/**
 * Body-rate output limits [rad/s]
 * @group DFBC
 */
PARAM_DEFINE_FLOAT(DFBC_W_MIN, -6.0f);
PARAM_DEFINE_FLOAT(DFBC_W_MAX, 6.0f);

/**
 * Thrust scaling
 * @group DFBC
 */
PARAM_DEFINE_FLOAT(DFBC_MIN_THR, 0.5f);
PARAM_DEFINE_FLOAT(DFBC_MAX_THR, 2.0f);

/**
 * Max tilt [degree]
 *
 * @min 20
 * @max 70
 * @group DFBC
 */
PARAM_DEFINE_FLOAT(DFBC_MAX_TILT, 60.0f);
