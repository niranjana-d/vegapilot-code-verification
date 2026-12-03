idf_component_register(
    SRCS "../../firmware/system/failsafe_action_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/control/altitude_hold"
                 "../../firmware/control/altitude_setpoint"
                 "../../firmware/control/altitude_controller"
                 "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_altitude_mode_runtime vegapilot_failsafe
             vegapilot_mission
)
