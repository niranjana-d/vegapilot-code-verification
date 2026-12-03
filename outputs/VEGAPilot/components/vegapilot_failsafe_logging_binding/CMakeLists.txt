idf_component_register(
    SRCS "../../firmware/system/failsafe_logging_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/logging"
                 "../../firmware/common"
    REQUIRES vegapilot_safety_cycle vegapilot_logging
)
