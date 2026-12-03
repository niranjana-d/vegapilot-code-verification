idf_component_register(
    SRCS "../../firmware/system/zero_velocity_ekf_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_sensor_health
)
