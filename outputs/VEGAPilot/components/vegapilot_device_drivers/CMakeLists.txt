idf_component_register(
    SRCS "../../firmware/drivers/barometer/ms5611.c"
         "../../firmware/drivers/imu/icm42688p.c"
    INCLUDE_DIRS "../../firmware/drivers/barometer"
                "../../firmware/drivers/imu"
                "../../firmware/common"
)
