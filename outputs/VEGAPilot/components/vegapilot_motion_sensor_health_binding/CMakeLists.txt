idf_component_register(
    SRCS "../../firmware/system/motion_sensor_health_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_sensor_health vegapilot_failsafe
)
