idf_component_register(
    SRCS "../../firmware/system/autonomous_setpoint_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/control/velocity_controller"
                 "../../firmware/common"
    REQUIRES vegapilot_velocity_controller
             vegapilot_altitude_mode_runtime
             vegapilot_altitude_controller
             vegapilot_autonomous_control_binding
             vegapilot_position_hold_binding
             vegapilot_mission_control_binding
             vegapilot_safety_cycle
)
