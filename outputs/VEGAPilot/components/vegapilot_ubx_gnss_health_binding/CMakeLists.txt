idf_component_register(
    SRCS "../../firmware/system/ubx_nav_pvt_health_binding.c"
    INCLUDE_DIRS "../../firmware/system"
                 "../../firmware/drivers/gnss"
                 "../../firmware/health"
                 "../../firmware/interfaces"
                 "../../firmware/common"
    REQUIRES vegapilot_ubx_gnss vegapilot_sensor_health
)
