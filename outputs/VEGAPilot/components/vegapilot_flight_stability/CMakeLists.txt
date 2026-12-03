idf_component_register(
    SRCS "../../firmware/health/flight_stability.c"
    INCLUDE_DIRS "../../firmware/health"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/failsafe"
                 "../../firmware/flight_modes"
                 "../../firmware/math"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_math vegapilot_failsafe
)
