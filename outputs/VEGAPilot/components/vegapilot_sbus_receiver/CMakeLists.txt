idf_component_register(
    SRCS "../../firmware/drivers/receiver/sbus_receiver.c"
    INCLUDE_DIRS "../../firmware/drivers/receiver"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_sensor_calibration
)
