/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#pragma once

#include <matrix/matrix/math.hpp>


#ifdef __cplusplus
extern "C" {
#endif

    typedef float tinytype;

    // Fixed controller dimensions for the generated attitude MPC problem.
    #define TINY_NX 4
    #define TINY_NU 3
    #define TINY_N 5
    #define TINY_NM1 (TINY_N - 1)
    #define TINY_DECISION_DIM (TINY_NX * TINY_N + TINY_NU * TINY_NM1)
    #define TINY_CONSTRAINT_DIM ((TINY_NX + TINY_NU) * TINY_NM1)

    typedef matrix::Vector<tinytype, TINY_NX> tiny_VectorNx;
    typedef matrix::Vector<tinytype, TINY_NU> tiny_VectorNu;
    typedef matrix::Vector<tinytype, TINY_N> tiny_VectorN;
    typedef matrix::Vector<tinytype, TINY_NM1> tiny_VectorNm1;
    typedef matrix::Vector<tinytype, TINY_DECISION_DIM> tiny_VectorDecision;
    typedef matrix::Vector<tinytype, TINY_CONSTRAINT_DIM> tiny_VectorConstraint;

    typedef matrix::SquareMatrix<tinytype, TINY_NX> tiny_MatrixNxNx;
    typedef matrix::SquareMatrix<tinytype, TINY_NU> tiny_MatrixNuNu;

    typedef matrix::Matrix<tinytype, TINY_NX, TINY_NU> tiny_MatrixNxNu;
    typedef matrix::Matrix<tinytype, TINY_NU, TINY_NX> tiny_MatrixNuNx;
    typedef matrix::Matrix<tinytype, TINY_NX, TINY_N> tiny_MatrixNxN;
    typedef matrix::Matrix<tinytype, TINY_NU, TINY_NM1> tiny_MatrixNuNm1;
    typedef matrix::Matrix<tinytype, TINY_CONSTRAINT_DIM, TINY_DECISION_DIM> tiny_MatrixConstraintDecision;
    typedef matrix::SquareMatrix<tinytype, TINY_DECISION_DIM> tiny_MatrixDecisionDecision;

    // Backward-compatible aliases used by generated code and examples.
    typedef tiny_MatrixNxN tinyMatrix;
    typedef tiny_VectorNx tinyVector;

    /**
     * Solution
     */
    typedef struct {
        int iter;
        int solved;
        tiny_MatrixNxN x;
        tiny_MatrixNuNm1 u;
    } TinySolution;

    /**
     * Matrices that must be recomputed with changes in time step, rho
     */
    typedef struct {
        tinytype rho;
        tiny_MatrixNuNx Kinf;
        tiny_MatrixNxNx Pinf;
        tiny_MatrixNuNu Quu_inv;
        tiny_MatrixNxNx AmBKt;
        tiny_MatrixNuNu C1;
        tiny_MatrixNxNx C2;

        // Add sensitivity matrices for Taylor updates
        tiny_MatrixNuNx dKinf_drho;
        tiny_MatrixNxNx dPinf_drho;
        tiny_MatrixNuNu dC1_drho;
        tiny_MatrixNxNx dC2_drho;
    } TinyCache;

    /**
     * User settings
     */
    typedef struct {
        tinytype abs_pri_tol;
        tinytype abs_dua_tol;
        int max_iter;
        int check_termination;
        int en_state_bound;
        int en_input_bound;

        // Add adaptive rho parameters
        int adaptive_rho;                  // Enable/disable adaptive rho (1/0)
        tinytype adaptive_rho_min;         // Minimum value for rho
        tinytype adaptive_rho_max;         // Maximum value for rho
        int adaptive_rho_enable_clipping;  // Enable/disable clipping of rho (1/0)

        // Freeze Riccati recursion across successive linearization updates.
        // When enabled, Kinf/Pinf stay fixed and only light cache updates run.
        int freeze_riccati;

        // Optional: run a small Riccati iteration budget even when freeze_riccati is on.
        // If > 0, overrides full freeze and runs this many iterations per update.
        int riccati_iter_budget;
        tinytype riccati_tol;
    } TinySettings;

    /**
     * Problem variables
     */
    typedef struct {
        int nx;
        int nu;
        int N;

        // State and input
        tiny_MatrixNxN x;
        tiny_MatrixNuNm1 u;

        // Linear control cost terms
        tiny_MatrixNxN q;
        tiny_MatrixNuNm1 r;

        // Linear Riccati backward pass terms
        tiny_MatrixNxN p;
        tiny_MatrixNuNm1 d;

        // Auxiliary variables
        tiny_MatrixNxN v;
        tiny_MatrixNxN vnew;
        tiny_MatrixNuNm1 z;
        tiny_MatrixNuNm1 znew;

        // Dual variables
        tiny_MatrixNxN g;
        tiny_MatrixNuNm1 y;

        // Q, R, A, B given by user
        tiny_VectorNx Q;
        tiny_VectorNu R;
        tiny_MatrixNxNx Adyn;
        tiny_MatrixNxNu Bdyn;

        // State and input bounds
        tiny_MatrixNxN x_min;
        tiny_MatrixNxN x_max;
        tiny_MatrixNuNm1 u_min;
        tiny_MatrixNuNm1 u_max;

        // Reference trajectory to track for one horizon
        tiny_MatrixNxN Xref;
        tiny_MatrixNuNm1 Uref;

        // Temporaries
        tiny_VectorNu Qu;

        // Variables for keeping track of solve status
        tinytype primal_residual_state;
        tinytype primal_residual_input;
        tinytype dual_residual_state;
        tinytype dual_residual_input;
        int status;
        int iter;
    } TinyWorkspace;

    /**
     * Main TinyMPC solver structure that holds all information.
     */
    typedef struct {
        TinySolution *solution; // Solution
        TinySettings *settings; // Problem settings
        TinyCache *cache;       // Problem cache
        TinyWorkspace *work;    // Solver workspace
    } TinySolver;

    // Add at the top with other definitions
    #define BENCH_NX 12
    #define BENCH_NU 4

#ifdef __cplusplus
}
#endif
