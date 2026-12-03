idf_component_register(
    SRCS "../../firmware/system/stabilized_control_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/control/attitude_controller"
                 "../../firmware/control/rate_controller"
                 "../../firmware/control/manual_control"
                 "../../firmware/control/motor_mixer"
                 "../../firmware/control/pid"
                 "../../firmware/flight_modes"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_attitude_controller vegapilot_rate_controller
             vegapilot_manual_control vegapilot_motor_mixer
             vegapilot_flight_modes vegapilot_math
)
