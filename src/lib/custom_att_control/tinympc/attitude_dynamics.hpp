/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#pragma once

#include "types.hpp"

#ifdef __cplusplus
extern "C" {
#endif

tiny_MatrixNxNx computeAd(tinytype wx, tinytype wy, tinytype wz, tinytype Ts);
tiny_MatrixNxNu computeBd(tinytype qw, tinytype qx, tinytype qy, tinytype qz, tinytype Ts);

#ifdef __cplusplus
}
#endif
