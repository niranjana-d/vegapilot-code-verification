#include "gnss_health_binding.h"

#include "../interfaces/sensors.h"

vp_result_t vp_gnss_health_bind_snapshot(
    const vp_sensor_health_snapshot_t *snapshot,
    vp_failsafe_input_t *out_failsafe_input)
{
    const uint32_t required_fields =
        VP_GNSS_HAS_POSITION | VP_GNSS_HAS_FIX;
    bool usable;

    if (snapshot == 0 || out_failsafe_input == 0 ||
        (int32_t)snapshot->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        snapshot->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    usable = snapshot->has_sample &&
        (snapshot->status == VP_SENSOR_HEALTH_HEALTHY ||
         snapshot->status == VP_SENSOR_HEALTH_DEGRADED) &&
        (snapshot->last_valid_fields & required_fields) == required_fields;
    out_failsafe_input->gnss_valid = usable;
    return VP_RESULT_OK;
}
