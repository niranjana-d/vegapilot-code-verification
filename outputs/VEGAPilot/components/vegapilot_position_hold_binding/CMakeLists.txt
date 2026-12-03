idf_component_register(
    SRCS "../../firmware/system/position_hold_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/control/position_controller"
                 "../../firmware/control/velocity_controller"
                 "../../firmware/control/pid"
                 "../../firmware/flight_modes"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_position_controller vegapilot_velocity_controller
             vegapilot_flight_modes
)
