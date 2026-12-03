idf_component_register(
    SRCS "../../firmware/control/altitude_setpoint/altitude_setpoint.c"
    INCLUDE_DIRS "../../firmware/control/altitude_setpoint"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_math
)
