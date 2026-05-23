/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#pragma once


// Default settings
#define TINY_DEFAULT_ABS_PRI_TOL        (1e-03)
#define TINY_DEFAULT_ABS_DUA_TOL        (1e-03)
#define TINY_DEFAULT_MAX_ITER           (1000)
#define TINY_DEFAULT_CHECK_TERMINATION  (1)
#define TINY_DEFAULT_EN_STATE_BOUND     (1)
#define TINY_DEFAULT_EN_INPUT_BOUND     (1)

// Riccati precompute tuning (override at compile time with -D flags).
// Lower iterations + warm-start dramatically reduce per-step cost.
#ifndef TINY_RICCATI_MAX_ITER
#define TINY_RICCATI_MAX_ITER           (20)
#endif
#ifndef TINY_RICCATI_TOL
#define TINY_RICCATI_TOL                (1e-4)
#endif
#ifndef TINY_RICCATI_WARM_START
#define TINY_RICCATI_WARM_START         (1)
#endif
