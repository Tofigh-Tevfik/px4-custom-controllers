/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#include "attitude_dynamics.hpp"

tiny_MatrixNxNx computeAd(tinytype wx, tinytype wy, tinytype wz, tinytype Ts) {
    tiny_MatrixNxNx Ad;
    Ad.setIdentity();
    const tinytype halfTs = static_cast<tinytype>(0.5) * Ts;

    // Ad = I + Ts * 0.5 * Omega(w)
    Ad(0, 1) = -halfTs * wx;
    Ad(0, 2) = -halfTs * wy;
    Ad(0, 3) = -halfTs * wz;

    Ad(1, 0) =  halfTs * wx;
    Ad(1, 2) =  halfTs * wz;
    Ad(1, 3) = -halfTs * wy;

    Ad(2, 0) =  halfTs * wy;
    Ad(2, 1) = -halfTs * wz;
    Ad(2, 3) =  halfTs * wx;

    Ad(3, 0) =  halfTs * wz;
    Ad(3, 1) =  halfTs * wy;
    Ad(3, 2) = -halfTs * wx;

    return Ad;
}
