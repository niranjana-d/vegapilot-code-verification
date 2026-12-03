idf_component_register(
    SRCS "../../firmware/communication/mavlink/mavlink_failsafe_status.c"
    INCLUDE_DIRS "../../firmware/communication/mavlink"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink vegapilot_failsafe
)
