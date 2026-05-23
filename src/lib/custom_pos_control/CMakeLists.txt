# Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

px4_add_library(custom_pos_control
    custom_pos_controller.hpp
    dfbc_attitude_controller.cpp
    mpc_pos_controller.cpp

    tinympc/admm.cpp
    tinympc/tiny_api.cpp
    tinympc/tiny_data.cpp
    tinympc/rho_benchmark.cpp
)

target_include_directories(custom_pos_control
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tinympc
)

px4_add_library(custom_pos_control_cmpc
    custom_pos_controller.hpp
    cmpc_pos_controller.cpp

    tinycmpc/admm.cpp
    tinycmpc/tiny_api.cpp
    tinycmpc/tiny_data.cpp
    tinycmpc/rho_benchmark.cpp
)

target_include_directories(custom_pos_control_cmpc
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/tinycmpc
)

# Rename tinycmpc C symbols so tinycmpc and tinympc can be linked in the same PX4 binary.
target_compile_definitions(custom_pos_control_cmpc
    PRIVATE
        tiny_solver=tinycmpc_solver
        tiny_initialize_runtime_defaults=tinycmpc_initialize_runtime_defaults
        tiny_setup=tinycmpc_setup
        tiny_precompute_and_set_cache=tinycmpc_precompute_and_set_cache
        compute_sensitivity_matrices=tinycmpc_compute_sensitivity_matrices
        tiny_update_matrices_with_derivatives=tinycmpc_update_matrices_with_derivatives
        tiny_solve=tinycmpc_solve
        tiny_update_settings=tinycmpc_update_settings
        tiny_set_default_settings=tinycmpc_set_default_settings
        tiny_set_x0=tinycmpc_set_x0
        tiny_set_x_ref=tinycmpc_set_x_ref
        tiny_set_u_ref=tinycmpc_set_u_ref
        tiny_set_state_weights_uniform=tinycmpc_set_state_weights_uniform
        tiny_set_state_weights_horizon=tinycmpc_set_state_weights_horizon
        tiny_initialize_sensitivity_matrices=tinycmpc_initialize_sensitivity_matrices
        construct_once=tinycmpc_construct_once
        initialize_solution=tinycmpc_initialize_solution
        initialize_settings=tinycmpc_initialize_settings
        initialize_workspace=tinycmpc_initialize_workspace
        tinympc_solution_storage=tinycmpc_solution_storage
        tinympc_cache_storage=tinycmpc_cache_storage
        tinympc_settings_storage=tinycmpc_settings_storage
        tinympc_work_storage=tinycmpc_work_storage
        tinympc_solution=tinycmpc_solution
        tinympc_cache=tinycmpc_cache
        tinympc_settings=tinycmpc_settings
        tinympc_work=tinycmpc_work
        tinympc_constructed=tinycmpc_constructed
        solve=tinycmpc_solve_admm
        update_primal=tinycmpc_update_primal
        backward_pass_grad=tinycmpc_backward_pass_grad
        forward_pass=tinycmpc_forward_pass
        update_slack=tinycmpc_update_slack
        update_dual=tinycmpc_update_dual
        update_linear_cost=tinycmpc_update_linear_cost
        termination_condition=tinycmpc_termination_condition
        initialize_format_matrices=tinycmpc_initialize_format_matrices
        format_matrices=tinycmpc_format_matrices
        compute_residuals=tinycmpc_compute_residuals
        predict_rho=tinycmpc_predict_rho
        update_matrices_with_derivatives=tinycmpc_update_matrices_with_derivatives_internal
        benchmark_rho_adaptation=tinycmpc_benchmark_rho_adaptation
        micros=tinycmpc_micros
)
