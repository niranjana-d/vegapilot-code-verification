idf_component_register(
    SRCS "../../firmware/system/mavlink_failsafe_status_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/communication/mavlink"
                 "../../firmware/common"
    REQUIRES vegapilot_safety_cycle vegapilot_mavlink_failsafe_status
)
