idf_component_register(
    SRCS "../../firmware/communication/mavlink/mavlink.c"
         "../../firmware/communication/mavlink/mavlink_signing.c"
         "../../firmware/communication/mavlink/mavlink_signing_store.c"
         "../../firmware/communication/mavlink/mavlink_signing_setup.c"
         "../../firmware/communication/mavlink/mavlink_identity.c"
         "../../firmware/communication/mavlink/mavlink_tx_queue.c"
         "../../firmware/communication/mavlink/mavlink_telemetry_scheduler.c"
         "../../firmware/communication/mavlink/mavlink_transport.c"
         "../../firmware/communication/mavlink/mavlink_mock_transport.c"
         "../../firmware/communication/mavlink/mavlink_runtime.c"
         "../../firmware/communication/mavlink/mavlink_telemetry_publisher.c"
         "../../firmware/communication/mavlink/mavlink_standard_telemetry.c"
         "../../firmware/communication/mavlink/mavlink_command_protocol.c"
    INCLUDE_DIRS "../../firmware/communication/mavlink"
                 "../../firmware/common"
)

set(VP_MAVLINK_COMMON_INCLUDE_DIR "" CACHE PATH
    "Root of official generated MAVLink headers containing common/mavlink.h")
if(VP_MAVLINK_COMMON_INCLUDE_DIR)
    target_sources(${COMPONENT_LIB} PRIVATE
        "../../firmware/communication/mavlink/mavlink_common_adapter.c")
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${VP_MAVLINK_COMMON_INCLUDE_DIR}")
endif()
