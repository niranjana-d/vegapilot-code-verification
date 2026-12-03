idf_component_register(
    SRCS "../../firmware/system/flight_control_safety_runtime_binding.c"
    INCLUDE_DIRS "../../firmware/system"
    REQUIRES vegapilot_flight_control_runtime_binding
             vegapilot_safety_cycle
)
