idf_component_register(
    SRCS "../../firmware/system/estimator_health_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_math vegapilot_failsafe
)
