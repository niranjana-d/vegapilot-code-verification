idf_component_register(
    SRCS "../../firmware/communication/mavlink/mavlink_application_dispatcher.c"
    INCLUDE_DIRS "../../firmware/communication/mavlink"
                 "../../firmware/mission"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink vegapilot_mission
             vegapilot_mavlink_parameter_protocol
)
