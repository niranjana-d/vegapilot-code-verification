idf_component_register(
    SRCS "../../firmware/system/parameter_readiness_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/parameters"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_parameters vegapilot_flight_modes
)
