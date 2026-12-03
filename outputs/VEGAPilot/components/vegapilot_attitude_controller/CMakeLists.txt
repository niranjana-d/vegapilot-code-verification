idf_component_register(
    SRCS "../../firmware/control/attitude_controller/attitude_controller.c"
    INCLUDE_DIRS "../../firmware/control/attitude_controller"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_math
)
