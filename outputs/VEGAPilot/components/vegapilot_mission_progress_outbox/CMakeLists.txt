idf_component_register(
    SRCS "../../firmware/system/mission_progress_outbox.c"
         "../../firmware/system/mission_progress_runtime_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/mission"
                 "../../firmware/communication/mavlink"
                 "../../firmware/common"
    REQUIRES vegapilot_mission vegapilot_mission_control_binding
)
