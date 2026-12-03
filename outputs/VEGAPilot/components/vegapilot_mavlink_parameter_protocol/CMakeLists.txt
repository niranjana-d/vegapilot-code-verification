idf_component_register(
    SRCS "../../firmware/communication/mavlink/mavlink_parameter_protocol.c"
    INCLUDE_DIRS "../../firmware/communication/mavlink"
                 "../../firmware/parameters"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink vegapilot_parameters
)
