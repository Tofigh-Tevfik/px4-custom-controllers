# Copyright (c) 2026 Tofigh Tevfik. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

# CMakeLists.txt

px4_add_module(
    MODULE modules_trajectory_reader
    MAIN trajectory_reader
    SRCS
        trajectory_reader.cpp
    DEPENDS
        px4_work_queue
)