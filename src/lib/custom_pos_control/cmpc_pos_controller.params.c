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

/**
 * CMPC stage weights in the quadratic cost
 *
 * 1: before every solve, a finite-horizon Riccati pass over the stage weights (terminal cost = P_inf, see
 * CMPC_RIC_FULL) gives stage-dependent gains for the ADMM, so the convolutional re-weighting acts on the feedback.
 * 0: the stage weights enter only the linear cost term (the previous behaviour; the gains stay the nominal Kinf).
 *
 * @boolean
 * @group CMPC
 */
PARAM_DEFINE_INT32(CMPC_FHR_EN, 1);

/**
 * CMPC full Riccati recompute
 *
 * 1: before every solve, the infinite-horizon Riccati terms (P_inf, K_inf and the ADMM cache) are recomputed from
 * the mean stage weights over the horizon, so the convolutional weights act on the terminal cost as well as on the
 * stage gains (the first and last nodes of the convolution always get the minimum weight).
 * 0: the terminal cost stays the cached P_inf of the nominal weights.
 *
 * @boolean
 * @group CMPC
 */
PARAM_DEFINE_INT32(CMPC_RIC_FULL, 1);
