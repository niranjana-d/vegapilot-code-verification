idf_component_register(
    SRCS "../../firmware/system/flight_control_cycle_binding.c"
    INCLUDE_DIRS "../../firmware/system"
    REQUIRES vegapilot_flight_control_dispatch_binding
             vegapilot_actuator_output
)
