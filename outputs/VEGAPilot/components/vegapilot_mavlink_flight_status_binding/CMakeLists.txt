idf_component_register(
    SRCS "../../firmware/system/mavlink_flight_status_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/communication/mavlink"
                 "../../firmware/flight_modes"
                 "../../firmware/failsafe"
                 "../../firmware/common"
    REQUIRES vegapilot_flight_modes vegapilot_failsafe vegapilot_mavlink
)
