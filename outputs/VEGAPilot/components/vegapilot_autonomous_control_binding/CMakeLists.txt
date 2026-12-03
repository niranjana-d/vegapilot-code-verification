idf_component_register(
    SRCS "../../firmware/system/autonomous_control_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/control/attitude_controller"
                 "../../firmware/control/rate_controller"
                 "../../firmware/control/motor_mixer"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_acceleration_to_attitude_binding
             vegapilot_attitude_controller vegapilot_rate_controller
             vegapilot_motor_mixer vegapilot_flight_modes
)
