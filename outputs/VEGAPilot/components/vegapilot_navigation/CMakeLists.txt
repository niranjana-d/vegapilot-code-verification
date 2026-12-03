idf_component_register(
    SRCS "../../firmware/navigation/navigation.c"
         "../../firmware/navigation/rtl_guidance.c"
         "../../firmware/navigation/landing_guidance.c"
         "../../firmware/navigation/landing_controller_binding.c"
    INCLUDE_DIRS "../../firmware/navigation"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_position_controller vegapilot_altitude_controller
)
