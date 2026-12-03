idf_component_register(
    SRCS "../../firmware/estimation/state_estimator/ekf.c"
         "../../firmware/estimation/state_estimator/ekf_stationary_initializer.c"
         "../../firmware/estimation/state_estimator/ekf_history.c"
         "../../firmware/estimation/state_estimator/imu_stationarity_candidate.c"
    INCLUDE_DIRS "../../firmware/estimation/state_estimator"
                 "../../firmware/math"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_math
)
