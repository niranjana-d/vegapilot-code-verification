idf_component_register(
    SRCS "../../firmware/control/altitude_hold/altitude_hold.c"
    INCLUDE_DIRS "../../firmware/control/altitude_hold"
                 "../../firmware/control/altitude_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_altitude_controller
)
