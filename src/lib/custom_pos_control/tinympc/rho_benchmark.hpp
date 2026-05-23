/****************************************************************************
 *
 *   Portions derived from TinyMPC. See THIRD_PARTY_LICENSES.md.
 *
 * SPDX-License-Identifier: MIT
 *
 ****************************************************************************/

#pragma once
#include <cstdint>
#include "types.hpp"

struct RhoAdapter {
    tinytype rho_min;
    tinytype rho_max;
    bool clip;
    bool matrices_initialized;

    // Pre-allocated matrices for formatting
    tiny_MatrixConstraintA A_matrix;
    tiny_VectorConstraint z_vector;
    tiny_VectorConstraint y_vector;
    tiny_VectorDecision x_decision;
    tiny_MatrixDecisionSquare P_matrix;
    tiny_VectorDecision q_vector;

    // Pre-allocated matrices for residual computation
    tiny_VectorConstraint Ax_vector;
    tiny_VectorConstraint r_prim_vector;
    tiny_VectorDecision r_dual_vector;
    tiny_VectorDecision Px_vector;
    tiny_VectorDecision ATy_vector;

    // Dimensions
    int format_nx;
    int format_nu;
    int format_N;
};

struct RhoBenchmarkResult {
    uint32_t time_us;
    tinytype initial_rho;
    tinytype final_rho;
    tinytype pri_res;
    tinytype dual_res;
    tinytype pri_norm;
    tinytype dual_norm;
};

// Initialize matrices for formatting
void initialize_format_matrices(RhoAdapter* adapter, int nx, int nu, int N);

// Format matrices for residual computation
void format_matrices(
    RhoAdapter* adapter,
    const tiny_MatrixNxNh& x_prev,
    const tiny_MatrixNuNhm1& u_prev,
    const tiny_MatrixNxNh& v_prev,
    const tiny_MatrixNuNhm1& z_prev,
    const tiny_MatrixNxNh& g_prev,
    const tiny_MatrixNuNhm1& y_prev,
    TinyCache* cache,
    TinyWorkspace* work,
    int N
);

// Compute residuals
void compute_residuals(
    RhoAdapter* adapter,
    tinytype* pri_res,
    tinytype* dual_res,
    tinytype* pri_norm,
    tinytype* dual_norm
);

// Predict new rho value
tinytype predict_rho(
    RhoAdapter* adapter,
    tinytype pri_res,
    tinytype dual_res,
    tinytype pri_norm,
    tinytype dual_norm,
    tinytype current_rho
);

// Update matrices using derivatives
void update_matrices_with_derivatives(TinyCache* cache, tinytype new_rho);


// Main benchmark function
void benchmark_rho_adaptation(
    RhoAdapter* adapter,
    const tiny_MatrixNxNh& x_prev,
    const tiny_MatrixNuNhm1& u_prev,
    const tiny_MatrixNxNh& v_prev,
    const tiny_MatrixNuNhm1& z_prev,
    const tiny_MatrixNxNh& g_prev,
    const tiny_MatrixNuNhm1& y_prev,
    TinyCache* cache,
    TinyWorkspace* work,
    int N,
    RhoBenchmarkResult* result
);
