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
 * Thrust-cone input constraint (MPC and CMPC)
 *
 * 1: the commanded total acceleration u_k + a_ref,k at every horizon node is constrained to the envelope
 * {tilt <= MPC_MAX_TILT, upward thrust >= MPC_MIN_THR g, thrust <= MPC_MAX_THR g} (projection in the ADMM slack
 * update), and the projected slack z_0 + a_ref,0 is commanded. 0: the old per-axis box |u| <= 10 m/s^2 on u, and the
 * primal u_0 + a_ref,0 is commanded. The 4-stage mapping runs after both as a safety layer.
 *
 * @boolean
 * @group MPC
 */
PARAM_DEFINE_INT32(MPC_CONE_EN, 1);

/**
 * Tilt braking margin of the attitude rate reference [degree]
 *
 * The part of the flatness rate reference (MPC_ATT_RREF_EN) that increases the tilt is scaled from full strength at
 * (MPC_MAX_TILT - margin) down to zero at MPC_MAX_TILT, so the reference rotation slows down before the tilt limit.
 * 0: removed only once the thrust vector is at the tilt limit. Used by MPC and CMPC.
 *
 * @min 0
 * @max 20
 * @group MPC
 */
PARAM_DEFINE_FLOAT(MPC_RREF_TBRK, 8.0f);

/**
 * Centred jerk estimate for the attitude rate reference
 *
 * 1: the reference jerk is the least-squares slope of the reference acceleration over samples -2..+2 (two remembered
 * past samples and two future ones; zero phase). 0: forward difference of samples 0 and 1. Used by MPC and CMPC.
 *
 * @boolean
 * @group MPC
 */
PARAM_DEFINE_INT32(MPC_RREF_JSMTH, 1);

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
