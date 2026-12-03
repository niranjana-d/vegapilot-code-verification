idf_component_register(
    SRCS "../../firmware/platform/esp32/vp_nvs_store.c"
    INCLUDE_DIRS "../../firmware/platform/esp32"
                 "../../firmware/parameters"
                 "../../firmware/mission"
                 "../../firmware/calibration"
                 "../../firmware/common"
    REQUIRES nvs_flash vegapilot_parameters vegapilot_mission
             vegapilot_sensor_calibration
)
