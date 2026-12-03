idf_component_register(
    SRCS "../../firmware/failsafe/failsafe.c"
    INCLUDE_DIRS "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_flight_modes
)
