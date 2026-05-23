/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#include "attitude_dynamics.hpp"

tiny_MatrixNxNu computeBd(tinytype qw, tinytype qx, tinytype qy, tinytype qz, tinytype Ts) {
    tiny_MatrixNxNu Bd;
    Bd.setZero();
    const tinytype halfTs = static_cast<tinytype>(0.5) * Ts;

    // Bd = Ts * 0.5 * d(quat_dot)/d(w), size 4x3
    // Column wx
    Bd(0, 0) = -halfTs * qx;
    Bd(1, 0) =  halfTs * qw;
    Bd(2, 0) =  halfTs * qz;
    Bd(3, 0) = -halfTs * qy;

    // Column wy
    Bd(0, 1) = -halfTs * qy;
    Bd(1, 1) = -halfTs * qz;
    Bd(2, 1) =  halfTs * qw;
    Bd(3, 1) =  halfTs * qx;

    // Column wz
    Bd(0, 2) = -halfTs * qz;
    Bd(1, 2) =  halfTs * qy;
    Bd(2, 2) = -halfTs * qx;
    Bd(3, 2) =  halfTs * qw;

    return Bd;
}
