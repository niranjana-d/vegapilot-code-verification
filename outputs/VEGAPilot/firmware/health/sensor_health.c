#include "sensor_health.h"

static void record_failure(vp_sensor_health_t *health)
{
    if (health->consecutive_failures < UINT32_MAX) {
        health->consecutive_failures++;
    }
    health->status = health->consecutive_failures >=
                             health->config.failures_before_fault
                         ? VP_SENSOR_HEALTH_FAULT
                         : VP_SENSOR_HEALTH_DEGRADED;
}

vp_result_t vp_sensor_health_initialize(
    const vp_sensor_health_config_t *config,
    vp_sensor_health_t *out_health)
{
    if (config == 0 || out_health == 0 || config->required_fields == 0U ||
        config->maximum_age_us == 0U || config->failures_before_fault == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    out_health->config = *config;
    out_health->status = VP_SENSOR_HEALTH_UNKNOWN;
    out_health->last_result = VP_RESULT_NOT_READY;
    out_health->has_sample = false;
    out_health->last_sample_time_us = 0U;
    out_health->last_valid_fields = 0U;
    out_health->consecutive_failures = 0U;
    return VP_RESULT_OK;
}

vp_result_t vp_sensor_health_observe(
    vp_sensor_health_t *health,
    const vp_result_t read_result,
    const vp_sample_header_t *header,
    const uint32_t valid_fields,
    const vp_time_us_t now_us)
{
    if (health == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    health->last_result = read_result;

    if (read_result == VP_RESULT_NOT_READY) {
        return VP_RESULT_OK;
    }
    if (read_result != VP_RESULT_OK) {
        record_failure(health);
        return VP_RESULT_OK;
    }
    if (header == 0 || !header->timestamp_valid ||
        header->sample_time_us > now_us ||
        (health->has_sample &&
         header->sample_time_us <= health->last_sample_time_us)) {
        record_failure(health);
        health->last_result = VP_RESULT_DATA_INVALID;
        return VP_RESULT_OK;
    }

    health->has_sample = true;
    health->last_sample_time_us = header->sample_time_us;
    health->last_valid_fields = valid_fields;
    health->consecutive_failures = 0U;
    health->status = (valid_fields & health->config.required_fields) ==
                             health->config.required_fields
                         ? VP_SENSOR_HEALTH_HEALTHY
                         : VP_SENSOR_HEALTH_DEGRADED;
    return VP_RESULT_OK;
}

vp_result_t vp_sensor_health_get_snapshot(
    const vp_sensor_health_t *health,
    const vp_time_us_t now_us,
    vp_sensor_health_snapshot_t *out_snapshot)
{
    if (health == 0 || out_snapshot == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    out_snapshot->status = health->status;
    out_snapshot->last_result = health->last_result;
    out_snapshot->has_sample = health->has_sample;
    out_snapshot->sample_time_us = health->last_sample_time_us;
    out_snapshot->sample_age_us = 0U;
    out_snapshot->last_valid_fields = health->last_valid_fields;
    out_snapshot->consecutive_failures = health->consecutive_failures;

    if (health->has_sample) {
        if (now_us < health->last_sample_time_us) {
            out_snapshot->status = VP_SENSOR_HEALTH_FAULT;
        } else {
            out_snapshot->sample_age_us = now_us - health->last_sample_time_us;
            if (out_snapshot->status != VP_SENSOR_HEALTH_FAULT &&
                out_snapshot->sample_age_us > health->config.maximum_age_us) {
                out_snapshot->status = VP_SENSOR_HEALTH_STALE;
            }
        }
    }
    return VP_RESULT_OK;
}
