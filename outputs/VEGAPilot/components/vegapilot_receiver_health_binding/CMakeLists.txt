idf_component_register(
    SRCS "../../firmware/system/receiver_health_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_receiver_health vegapilot_failsafe
)
