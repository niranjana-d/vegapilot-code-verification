idf_component_register(
    SRCS "../../firmware/system/battery_telemetry_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/communication/mavlink"
                 "../../firmware/common"
    REQUIRES vegapilot_battery_health vegapilot_mavlink
)
