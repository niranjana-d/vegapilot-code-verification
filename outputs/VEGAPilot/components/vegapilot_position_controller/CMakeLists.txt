idf_component_register(
    SRCS "../../firmware/control/position_controller/position_controller.c"
    INCLUDE_DIRS "../../firmware/control/position_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_pid vegapilot_math
)
