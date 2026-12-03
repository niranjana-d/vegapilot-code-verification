idf_component_register(
    SRCS "../../firmware/control/velocity_controller/velocity_controller.c"
    INCLUDE_DIRS "../../firmware/control/velocity_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_pid vegapilot_math
)
