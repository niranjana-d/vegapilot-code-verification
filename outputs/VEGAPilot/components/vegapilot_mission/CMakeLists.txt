idf_component_register(
    SRCS "../../firmware/mission/mission.c"
         "../../firmware/mission/mission_store.c"
         "../../firmware/mission/mission_guidance.c"
         "../../firmware/mission/mavlink_mission_upload.c"
    INCLUDE_DIRS "../../firmware/mission"
                 "../../firmware/navigation"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_navigation vegapilot_position_controller vegapilot_mavlink
)
