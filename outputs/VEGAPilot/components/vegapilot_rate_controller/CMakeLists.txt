idf_component_register(
    SRCS "../../firmware/control/rate_controller/rate_controller.c"
    INCLUDE_DIRS "../../firmware/control/rate_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_pid vegapilot_math
)
