idf_component_register(
    SRCS "../../firmware/calibration/sensor_calibration.c"
         "../../firmware/calibration/receiver_calibration.c"
         "../../firmware/calibration/calibration_store.c"
    INCLUDE_DIRS "../../firmware/calibration"
                 "../../firmware/common"
)
