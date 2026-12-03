idf_component_register(
    SRCS "../../firmware/system/mavlink_flight_command_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/communication/mavlink"
                 "../../firmware/flight_modes"
                 "../../firmware/failsafe"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink vegapilot_failsafe_action_binding
             vegapilot_actuator_output
)
