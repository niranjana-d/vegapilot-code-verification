idf_component_register(
    SRCS "../../firmware/system/flight_control_runtime_binding.c"
    INCLUDE_DIRS "../../firmware/system"
    REQUIRES vegapilot_autonomous_setpoint_binding
             vegapilot_flight_control_cycle_binding
)
