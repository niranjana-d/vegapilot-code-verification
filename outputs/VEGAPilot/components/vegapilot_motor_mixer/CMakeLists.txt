idf_component_register(
    SRCS "../../firmware/control/motor_mixer/motor_mixer.c"
    INCLUDE_DIRS "../../firmware/control/motor_mixer"
                 "../../firmware/math"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_math
)
