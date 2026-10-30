#pragma once

#include <matrix/matrix/math.hpp>

/*
 * TinyMPC dimensions for PX4 matrix backend.
 * Override from your build if you regenerate for a different problem size.
 */
#ifndef TINYMPC_NX
#define TINYMPC_NX 6
#endif

#ifndef TINYMPC_NU
#define TINYMPC_NU 3
#endif

#ifndef TINYMPC_HORIZON
#define TINYMPC_HORIZON 10
#endif

#define TINYMPC_HORIZON_M1 (TINYMPC_HORIZON - 1)
#define TINYMPC_X_DECISION_SIZE ((TINYMPC_NX * TINYMPC_HORIZON) + (TINYMPC_NU * TINYMPC_HORIZON_M1))
#define TINYMPC_CONSTRAINT_ROWS ((TINYMPC_NX + TINYMPC_NU) * TINYMPC_HORIZON_M1)

#if defined(__cplusplus)
static_assert(TINYMPC_NX > 0, "TINYMPC_NX must be > 0");
static_assert(TINYMPC_NU > 0, "TINYMPC_NU must be > 0");
static_assert(TINYMPC_HORIZON > 1, "TINYMPC_HORIZON must be > 1");
#endif

#ifdef __cplusplus
extern "C" {
#endif

    #ifndef TINYMPC_TINYTYPE
    #define TINYMPC_TINYTYPE float
    #endif
    typedef TINYMPC_TINYTYPE tinytype;

    // Fixed-size aliases for PX4 matrix operations.
    typedef matrix::Vector<tinytype, TINYMPC_NX> tiny_VectorNx;
    typedef matrix::Vector<tinytype, TINYMPC_NU> tiny_VectorNu;

    typedef matrix::SquareMatrix<tinytype, TINYMPC_NX> tiny_MatrixNxNx;
    typedef matrix::Matrix<tinytype, TINYMPC_NX, TINYMPC_NU> tiny_MatrixNxNu;
    typedef matrix::Matrix<tinytype, TINYMPC_NU, TINYMPC_NX> tiny_MatrixNuNx;
    typedef matrix::SquareMatrix<tinytype, TINYMPC_NU> tiny_MatrixNuNu;

    typedef matrix::Matrix<tinytype, TINYMPC_NX, TINYMPC_HORIZON> tiny_MatrixNxNh;
    typedef matrix::Matrix<tinytype, TINYMPC_NU, (TINYMPC_HORIZON - 1)> tiny_MatrixNuNhm1;

    typedef matrix::Matrix<tinytype, TINYMPC_CONSTRAINT_ROWS, TINYMPC_X_DECISION_SIZE> tiny_MatrixConstraintA;
    typedef matrix::Vector<tinytype, TINYMPC_CONSTRAINT_ROWS> tiny_VectorConstraint;
    typedef matrix::Vector<tinytype, TINYMPC_X_DECISION_SIZE> tiny_VectorDecision;
    typedef matrix::SquareMatrix<tinytype, TINYMPC_X_DECISION_SIZE> tiny_MatrixDecisionSquare;

    /**
     * Solution
     */
    typedef struct {
        int iter;
        int solved;
        tiny_MatrixNxNh x;       // nx x N
        tiny_MatrixNuNhm1 u;     // nu x N-1
    } TinySolution;

    /**
     * Matrices that must be recomputed with changes in time step, rho
     */
    typedef struct {
        tinytype rho;
        tiny_MatrixNuNx Kinf;    // nu x nx
        tiny_MatrixNxNx Pinf;    // nx x nx
        tiny_MatrixNuNu Quu_inv; // nu x nu
        tiny_MatrixNxNx AmBKt;   // nx x nx
        tiny_MatrixNuNu C1;
        tiny_MatrixNxNx C2;
        
        // Add sensitivity matrices for Taylor updates
        tiny_MatrixNuNx dKinf_drho;
        tiny_MatrixNxNx dPinf_drho;
        tiny_MatrixNuNu dC1_drho;
        tiny_MatrixNxNx dC2_drho;

        // Stage-dependent gains from a finite-horizon Riccati pass over the stage weights Q_stage
        // (tiny_update_stage_riccati, terminal P_N = Pinf). Used by the forward and backward passes when use_stage_gains.
        tiny_MatrixNuNx K_stage[TINYMPC_HORIZON_M1];
        tiny_MatrixNuNu Quu_inv_stage[TINYMPC_HORIZON_M1];
        tiny_MatrixNxNx AmBKt_stage[TINYMPC_HORIZON_M1];
        int use_stage_gains;

        // Full Riccati recompute (tiny_update_terminal_riccati): Kinf/Pinf/Quu_inv/AmBKt above follow the
        // mean stage weights over the horizon; the nominal cache from tiny_precompute_and_set_cache is kept here.
        tiny_MatrixNuNx Kinf_nom;
        tiny_MatrixNxNx Pinf_nom;
        tiny_MatrixNuNu Quu_inv_nom;
        tiny_MatrixNxNx AmBKt_nom;
        int full_riccati_active;
        int full_riccati_iters; // iterations of the last recompute (0: nominal cache)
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
        int en_input_cone;  // thrust-cone constraint on u_k + a_off_k instead of the u box (thrust_cone.hpp)
        
        // Add adaptive rho parameters
        int adaptive_rho;                  // Enable/disable adaptive rho (1/0)
        tinytype adaptive_rho_min;         // Minimum value for rho
        tinytype adaptive_rho_max;         // Maximum value for rho
        int adaptive_rho_enable_clipping;  // Enable/disable clipping of rho (1/0)
    } TinySettings;

    /**
     * Problem variables
     */
    typedef struct {
        int nx; // Number of states
        int nu; // Number of control inputs
        int N;  // Number of knotpoints in the horizon

        // State and input
        tiny_MatrixNxNh x;        // nx x N
        tiny_MatrixNuNhm1 u;      // nu x N-1

        // Linear control cost terms
        tiny_MatrixNxNh q;        // nx x N
        tiny_MatrixNuNhm1 r;      // nu x N-1

        // Linear Riccati backward pass terms
        tiny_MatrixNxNh p;        // nx x N
        tiny_MatrixNuNhm1 d;      // nu x N-1

        // Auxiliary variables
        tiny_MatrixNxNh v;        // nx x N
        tiny_MatrixNxNh vnew;     // nx x N
        tiny_MatrixNuNhm1 z;      // nu x N-1
        tiny_MatrixNuNhm1 znew;   // nu x N-1

        // Dual variables
        tiny_MatrixNxNh g;        // nx x N
        tiny_MatrixNuNhm1 y;      // nu x N-1



        // Q, R, A, B given by user
        tiny_VectorNx Q;         // nx x 1
        tiny_VectorNu R;         // nu x 1
        tiny_MatrixNxNx Adyn;    // nx x nx
        tiny_MatrixNxNu Bdyn;    // nx x nu

        // State and input bounds
        tiny_MatrixNxNh x_min;     // nx x N
        tiny_MatrixNxNh x_max;     // nx x N
        tiny_MatrixNuNhm1 u_min;   // nu x N-1
        tiny_MatrixNuNhm1 u_max;   // nu x N-1

        // Reference trajectory to track for one horizon
        tiny_MatrixNxNh Xref;      // nx x N
        tiny_MatrixNuNhm1 Uref;    // nu x N-1

        // Temporaries
        tiny_VectorNu Qu;         // nu x 1

        // Thrust-cone input constraint (settings->en_input_cone): the commanded acceleration at node k is u_k + a_off_k
        // (a_off = reference acceleration of that node), so z_k = Proj_C(u_k + y_k + a_off_k) - a_off_k.
        tiny_MatrixNuNhm1 a_off;  // nu x N-1
        tinytype cone_mu;         // tan(max tilt)
        tinytype cone_tmin;       // minimum upward thrust component [m/s^2]
        tinytype cone_fmax;       // maximum thrust [m/s^2]
        int cone_active_node0;    // last slack update: the projection moved node 0
        int cone_active_nodes;    // last slack update: number of nodes the projection moved


        
        // Variables for keeping track of solve status
        tinytype primal_residual_state;
        tinytype primal_residual_input;
        tinytype dual_residual_state;
        tinytype dual_residual_input;
        int status;
        int iter;

        // Stage-dependent diagonal state weights (one column per horizon step).
        tiny_MatrixNxNh Q_stage; // nx x N
        int q_stage_initialized;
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
    #define BENCH_NX TINYMPC_NX
    #define BENCH_NU TINYMPC_NU

#ifdef __cplusplus
}
#endif
