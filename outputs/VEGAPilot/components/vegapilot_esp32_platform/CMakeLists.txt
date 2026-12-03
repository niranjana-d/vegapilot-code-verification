idf_component_register(
    SRCS "../../firmware/platform/esp32/vp_time_esp32.c"
    INCLUDE_DIRS "../../firmware/platform/esp32" "../../firmware/platform/hal"
    REQUIRES esp_timer
)
