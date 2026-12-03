idf_component_register(
    SRCS "../../firmware/control/altitude_controller/altitude_controller.c"
    INCLUDE_DIRS "../../firmware/control/altitude_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_pid vegapilot_math
)
