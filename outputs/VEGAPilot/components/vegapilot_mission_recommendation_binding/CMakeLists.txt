idf_component_register(
    SRCS "../../firmware/system/mission_recommendation_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/mission"
                 "../../firmware/flight_modes"
                 "../../firmware/common"
    REQUIRES vegapilot_altitude_mode_runtime vegapilot_mission
)
