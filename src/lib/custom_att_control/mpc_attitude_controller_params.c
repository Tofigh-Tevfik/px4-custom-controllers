/**
 * Attitude MPC state weight for quaternion X
 *
 * @min 0
 * @group MPC_ATT
 */
PARAM_DEFINE_FLOAT(MPC_ATT_Q_X, 3500.0f);

/**
 * Attitude MPC state weight for quaternion Y
 *
 * @min 0
 * @group MPC_ATT
 */
PARAM_DEFINE_FLOAT(MPC_ATT_Q_Y, 3500.0f);

/**
 * Attitude MPC state weight for quaternion Z (yaw)
 *
 * @min 0
 * @group MPC_ATT
 */
PARAM_DEFINE_FLOAT(MPC_ATT_Q_Z, 30.0f);

/**
 * Attitude MPC rate reference (option A)
 *
 * When enabled, the position controller's (MPC or CMPC) flatness rotation rate of the thrust direction (from the reference jerk)
 * becomes part of the attitude MPC's reference: the attitude reference is rotated with it over the horizon,
 * and the same rate, expressed in the vehicle's current body frame, is the input reference u_ref. Following a
 * turning thrust direction then costs nothing and feedback acts only on the deviation.
 * Only the linear cost terms change; the Riccati cache is not recomputed. 0 = previous behaviour.
 *
 * @boolean
 * @group MPC_ATT
 */
PARAM_DEFINE_INT32(MPC_ATT_RREF_EN, 1);
