idf_component_register(
    SRCS "../../firmware/system/gnss_telemetry_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/interfaces"
                 "../../firmware/communication/mavlink"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink
)
