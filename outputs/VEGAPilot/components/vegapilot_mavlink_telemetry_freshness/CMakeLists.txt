idf_component_register(
    SRCS "../../firmware/system/mavlink_telemetry_freshness.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/communication/mavlink"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink
)
