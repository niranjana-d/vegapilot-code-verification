idf_component_register(
    SRCS "../../firmware/control/pid/pid.c"
    INCLUDE_DIRS "../../firmware/control/pid"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_math
)
