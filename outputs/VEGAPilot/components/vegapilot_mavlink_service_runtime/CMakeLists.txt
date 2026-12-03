idf_component_register(
    SRCS "../../firmware/communication/mavlink/mavlink_service_runtime.c"
    INCLUDE_DIRS "../../firmware/communication/mavlink"
                 "../../firmware/mission"
                 "../../firmware/system"
                 "../../firmware/common"
    REQUIRES vegapilot_mavlink_application_dispatcher
             vegapilot_mission_progress_outbox vegapilot_scheduler
             vegapilot_mavlink_failsafe_status
)
