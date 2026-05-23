/****************************************************************************
 *
 *   Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 ****************************************************************************/

// custom_pos_control_params.c

/**
 * Enable Custom Position Control
 * @boolean
 */

PARAM_DEFINE_INT32(CST_POS_CTRL_EN, 0);

/**
 * Custom Position Controller Type
 *
 * Switch between controllers
 *
 * @value 0 NO_CTRL
 * @value 1 DFBC
 * @value 2 MPC
 * @value 3 CMPC
 * @value 4 PX4_DEFAULT
 */
PARAM_DEFINE_INT32(CST_POS_CTRL_TYP, 0);

/**
 * INDI rate-setpoint correction gain
 *
 * Scales the incremental correction applied by the INDI layer
 * after the nominal attitude controller produces body-rate setpoints.
 *
 * @min 0.0
 * @max 5.0
 * @decimal 2
 */
PARAM_DEFINE_FLOAT(CST_INDI_GAIN, 1.0f);
