idf_component_register(
    SRCS "../../firmware/system/actuator_output.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/interfaces"
                 "../../firmware/flight_modes"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_math vegapilot_flight_modes
             vegapilot_failsafe_action_binding
             vegapilot_altitude_mode_runtime
)
