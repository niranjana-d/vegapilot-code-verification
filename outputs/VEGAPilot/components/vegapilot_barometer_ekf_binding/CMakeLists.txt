idf_component_register(
    SRCS "../../firmware/system/barometer_ekf_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/navigation"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_navigation vegapilot_state_estimator
             vegapilot_sensor_health
)
