idf_component_register(
    SRCS "../../firmware/system/imu_calibration_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/interfaces"
                 "../../firmware/calibration"
                 "../../firmware/common"
    REQUIRES vegapilot_sensor_calibration
)
