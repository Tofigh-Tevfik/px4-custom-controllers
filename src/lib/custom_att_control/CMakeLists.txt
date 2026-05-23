# Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

px4_add_library(custom_att_control
    custom_att_controller.hpp
    mpc_attitude_controller.cpp
    indi_attitude_controller.cpp

    tinympc/admm.cpp
    tinympc/tiny_api.cpp
    tinympc/tiny_data.cpp
    tinympc/rho_benchmark.cpp
    tinympc/Ad.cpp
    tinympc/Bd.cpp
)

target_include_directories(custom_att_control
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tinympc
)

# Rename TinyMPC C symbols so attitude and position TinyMPC variants can be linked together.
target_compile_definitions(custom_att_control
    PRIVATE
        tiny_solver=tinyatt_solver
        tiny_initialize_runtime_defaults=tinyatt_initialize_runtime_defaults
        tiny_setup=tinyatt_setup
        tiny_precompute_and_set_cache=tinyatt_precompute_and_set_cache
        compute_sensitivity_matrices=tinyatt_compute_sensitivity_matrices
        tiny_update_matrices_with_derivatives=tinyatt_update_matrices_with_derivatives
        tiny_solve=tinyatt_solve
        tiny_update_settings=tinyatt_update_settings
        tiny_set_default_settings=tinyatt_set_default_settings
        tiny_set_freeze_riccati=tinyatt_set_freeze_riccati
        tiny_set_riccati_budget=tinyatt_set_riccati_budget
        tiny_set_x0=tinyatt_set_x0
        tiny_set_x_ref=tinyatt_set_x_ref
        tiny_set_u_ref=tinyatt_set_u_ref
        tiny_set_dynamics_matrices=tinyatt_set_dynamics_matrices
        tiny_set_attitude_dynamics=tinyatt_set_attitude_dynamics
        tiny_initialize_sensitivity_matrices=tinyatt_initialize_sensitivity_matrices
        initialize_solution=tinyatt_initialize_solution
        initialize_settings=tinyatt_initialize_settings
        initialize_workspace=tinyatt_initialize_workspace
        tinympc_solution=tinyatt_solution
        tinympc_cache=tinyatt_cache
        tinympc_settings=tinyatt_settings
        tinympc_work=tinyatt_work
        solve=tinyatt_solve_admm
        update_primal=tinyatt_update_primal
        backward_pass_grad=tinyatt_backward_pass_grad
        forward_pass=tinyatt_forward_pass
        update_slack=tinyatt_update_slack
        update_dual=tinyatt_update_dual
        update_linear_cost=tinyatt_update_linear_cost
        termination_condition=tinyatt_termination_condition
        initialize_format_matrices=tinyatt_initialize_format_matrices
        format_matrices=tinyatt_format_matrices
        compute_residuals=tinyatt_compute_residuals
        predict_rho=tinyatt_predict_rho
        update_matrices_with_derivatives=tinyatt_update_matrices_with_derivatives_internal
        benchmark_rho_adaptation=tinyatt_benchmark_rho_adaptation
        micros=tinyatt_micros
        computeAd=tinyatt_computeAd
        computeBd=tinyatt_computeBd
)
