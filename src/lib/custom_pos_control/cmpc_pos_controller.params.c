/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

/**
 * Min X state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QX_MIN, 50.0f);

/**
 * Min Y state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QY_MIN, 50.0f);

/**
 * Min Z state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QZ_MIN, 50.0f);

/**
 * Max X state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QX_MAX, 150.0f);

/**
 * Max Y state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QY_MAX, 150.0f);

/**
 * Max Z state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QZ_MAX, 200.0f);

/**
 * Min VX state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QVX_MIN, 50.0f);

/**
 * Min VY state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QVY_MIN, 50.0f);

/**
 * Min VZ state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QVZ_MIN, 50.0f);

/**
 * Max VX state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QVX_MAX, 150.0f);

/**
 * Max VY state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QVY_MAX, 150.0f);

/**
 * Max VZ state weight
 *
 * @group CMPC
 */
PARAM_DEFINE_FLOAT(CMPC_QVZ_MAX, 200.0f);

/**
 * Convolution signal parameter
 */

PARAM_DEFINE_INT32(CMPC_SIGNAL_W0, 0);
PARAM_DEFINE_INT32(CMPC_SIGNAL_WR, 2);
PARAM_DEFINE_INT32(CMPC_SIGNAL_WL, 5);
PARAM_DEFINE_INT32(CMPC_SIGNAL_WD, 2);
