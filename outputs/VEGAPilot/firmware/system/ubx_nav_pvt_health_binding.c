#include "ubx_nav_pvt_health_binding.h"

vp_result_t vp_ubx_nav_pvt_health_binding_feed(
    vp_ubx_nav_pvt_parser_t *parser,
    vp_sensor_health_t *health,
    uint8_t byte,
    vp_time_us_t now_us,
    vp_gnss_sample_t *out_sample,
    bool *out_sample_ready)
{
    vp_result_t result;
    vp_result_t health_result;

    if (parser == 0 || health == 0 || out_sample == 0 ||
        out_sample_ready == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    result = vp_ubx_nav_pvt_parser_feed(parser, byte, now_us, out_sample,
                                        out_sample_ready);
    if (result == VP_RESULT_DATA_INVALID) {
        health_result = vp_sensor_health_observe(health, result, 0, 0U,
                                                 now_us);
        return health_result == VP_RESULT_OK ? result : health_result;
    }
    if (result != VP_RESULT_OK || !*out_sample_ready) {
        return result;
    }

    health_result = vp_sensor_health_observe(
        health, VP_RESULT_OK, &out_sample->header, out_sample->valid_fields,
        now_us);
    return health_result;
}
