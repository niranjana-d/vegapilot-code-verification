idf_component_register(
    SRCS "../../firmware/system/acceleration_to_attitude_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/common"
                 "../../firmware/math"
    REQUIRES vegapilot_math
)
