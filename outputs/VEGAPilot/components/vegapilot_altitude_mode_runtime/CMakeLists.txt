idf_component_register(
    SRCS "../../firmware/system/altitude_mode_runtime.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/control/altitude_hold"
                 "../../firmware/control/altitude_setpoint"
                 "../../firmware/control/altitude_controller"
                 "../../firmware/control/pid"
                 "../../firmware/flight_modes"
                 "../../firmware/health"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_altitude_hold vegapilot_altitude_setpoint
             vegapilot_flight_modes vegapilot_math
             vegapilot_receiver_health
)
