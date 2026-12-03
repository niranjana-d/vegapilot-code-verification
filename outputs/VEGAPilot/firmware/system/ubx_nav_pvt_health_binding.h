#ifndef VEGAPILOT_SYSTEM_UBX_NAV_PVT_HEALTH_BINDING_H
#define VEGAPILOT_SYSTEM_UBX_NAV_PVT_HEALTH_BINDING_H

#include "../drivers/gnss/ubx_nav_pvt.h"
#include "../health/sensor_health.h"

/* Feed one received byte and account only completed samples or malformed UBX
 * frames in the generic GNSS health tracker. now_us and sample time share the
 * caller's monotonic clock; partial/ignored frames do not refresh health.
 */
vp_result_t vp_ubx_nav_pvt_health_binding_feed(
    vp_ubx_nav_pvt_parser_t *parser,
    vp_sensor_health_t *health,
    uint8_t byte,
    vp_time_us_t now_us,
    vp_gnss_sample_t *out_sample,
    bool *out_sample_ready);

#endif
