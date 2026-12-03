#include "mavlink_telemetry_freshness.h"

static bool sample_is_fresh(const vp_telemetry_sample_age_t *sample,
                            vp_time_us_t now_us)
{
    return sample->timestamp_valid && sample->maximum_age_us > 0U &&
           sample->sample_time_us <= now_us &&
           now_us - sample->sample_time_us <= sample->maximum_age_us;
}

vp_result_t vp_mavlink_telemetry_freshness_apply(
    vp_mavlink_telemetry_snapshot_t *snapshot,
    const vp_mavlink_telemetry_freshness_t *freshness,
    vp_time_us_t now_us)
{
    if (snapshot == 0 || freshness == 0) return VP_RESULT_INVALID_ARGUMENT;

    snapshot->attitude_valid = snapshot->attitude_valid &&
                               sample_is_fresh(&freshness->attitude, now_us);
    snapshot->estimated_position_valid = snapshot->estimated_position_valid &&
        sample_is_fresh(&freshness->estimated_position, now_us);
    snapshot->raw_gps_valid = snapshot->raw_gps_valid &&
                              sample_is_fresh(&freshness->raw_gps, now_us);
    snapshot->battery_valid = snapshot->battery_valid &&
                              sample_is_fresh(&freshness->battery, now_us);
    return VP_RESULT_OK;
}
