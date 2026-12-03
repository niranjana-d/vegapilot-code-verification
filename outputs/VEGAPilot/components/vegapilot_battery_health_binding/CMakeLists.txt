idf_component_register(
    SRCS "../../firmware/system/battery_health_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/health"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_battery_health vegapilot_failsafe
)
