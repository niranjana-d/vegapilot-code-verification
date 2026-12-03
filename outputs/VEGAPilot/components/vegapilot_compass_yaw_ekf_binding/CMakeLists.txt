idf_component_register(
    SRCS "../../firmware/system/compass_yaw_ekf_binding.c"
         "../../firmware/system/compass_heading.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/health"
                 "../../firmware/estimation/state_estimator"
                 "../../firmware/interfaces"
                 "../../firmware/calibration"
                 "../../firmware/common"
    REQUIRES vegapilot_state_estimator vegapilot_sensor_health
             vegapilot_sensor_calibration
)
