# Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

# CMakeLists.txt

px4_add_module(
    MODULE modules_custom_pos_control
    MAIN custom_pos_control
    SRCS
        custom_pos_control.cpp
    DEPENDS
        px4_work_queue
        custom_pos_control
        custom_pos_control_cmpc
        custom_att_control
)
