idf_component_register(
    SRCS "../../firmware/health/receiver_health.c"
    INCLUDE_DIRS "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_math
)
