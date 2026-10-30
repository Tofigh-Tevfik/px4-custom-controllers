# CMakeLists.txt

px4_add_module(
    MODULE modules_tracking_logger
    MAIN tracking_logger
    SRCS
        tracking_logger.cpp
    DEPENDS
        px4_work_queue
)
