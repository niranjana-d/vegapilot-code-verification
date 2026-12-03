idf_component_register(
    SRCS "../../firmware/control/manual_control/manual_control.c"
    INCLUDE_DIRS "../../firmware/control/manual_control"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_receiver_health vegapilot_math
)
