idf_component_register(
    SRCS "../../firmware/system/flight_control_dispatch_binding.c"
    INCLUDE_DIRS "../../firmware/system"
    REQUIRES vegapilot_stabilized_control_binding
             vegapilot_autonomous_control_binding
)
