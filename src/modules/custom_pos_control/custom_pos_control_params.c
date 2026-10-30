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

/**
 * Position MPC/CMPC solver iteration limit
 *
 * Maximum ADMM iterations per position solve (every 10 ms). The solver is warm-started, so a few iterations per
 * step are enough to track; the limit bounds the worst-case CPU time while flying a trajectory. Without a limit a
 * fast trajectory needs about 10 (up to 13) iterations per solve; 5 tracks the same in SITL.
 * 50 restores the behaviour before this limit (tag fw-2026-09-30-solver-unlimited).
 *
 * @min 1
 * @max 50
 */
PARAM_DEFINE_INT32(CST_POS_MAXIT, 5);

/**
 * Attitude MPC solver iteration limit
 *
 * Maximum ADMM iterations per attitude solve (every 4 ms, MPC and CMPC). Bounds the worst-case CPU time.
 * Without a limit a fast trajectory needs about 9 (up to 16) iterations per solve; 4 tracks the same in SITL.
 * 25 restores the behaviour before this limit (tag fw-2026-09-30-solver-unlimited).
 *
 * @min 1
 * @max 25
 */
PARAM_DEFINE_INT32(CST_ATT_MAXIT, 4);
