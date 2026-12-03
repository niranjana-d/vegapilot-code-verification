#include "barometer_ekf_binding.h"

#include <math.h>
#include <string.h>

vp_result_t vp_barometer_ekf_binding_init(
    vp_barometer_ekf_binding_t *binding,
    const vp_barometer_ekf_binding_config_t *config)
{
    if (binding == NULL || config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!isfinite(config->variance_down_m2) ||
        config->variance_down_m2 <= 0.0f ||
        config->maximum_health_age_us == 0U ||
        !isfinite(config->maximum_absolute_altitude_m) ||
        config->maximum_absolute_altitude_m <= 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(binding, 0, sizeof(*binding));
    binding->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_barometer_ekf_binding_apply(
    vp_barometer_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_barometer_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_t *ekf,
    vp_barometer_ekf_binding_output_t *out_output)
{
    float down_position_m;
    vp_result_t result;

    if (binding == NULL || navigation == NULL || sample == NULL ||
        health == NULL || ekf == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if ((int32_t)health->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        health->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!health->has_sample || health->status != VP_SENSOR_HEALTH_HEALTHY ||
        health->last_result != VP_RESULT_OK ||
        health->sample_age_us > binding->config.maximum_health_age_us) {
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        sample->header.sample_time_us != health->sample_time_us ||
        (sample->valid_fields & VP_BAROMETER_HAS_ALTITUDE) == 0U ||
        (health->last_valid_fields & VP_BAROMETER_HAS_ALTITUDE) == 0U) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (sample->header.sample_time_us != ekf->last_imu_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(sample->altitude_m) ||
        fabsf(sample->altitude_m) >
            binding->config.maximum_absolute_altitude_m) {
        return VP_RESULT_DATA_INVALID;
    }

    result = vp_navigation_altitude_to_down(
        navigation, sample->altitude_m, sample->altitude_reference,
        &down_position_m);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_ekf_update_down_position_ned(
        ekf, sample->header.sample_time_us, down_position_m,
        binding->config.variance_down_m2);
    if (result != VP_RESULT_OK) {
        return result;
    }

    out_output->down_position_m = down_position_m;
    out_output->applied = true;
    return VP_RESULT_OK;
}

vp_result_t vp_barometer_ekf_binding_apply_recorded(
    vp_barometer_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_barometer_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_barometer_ekf_binding_output_t *out_output)
{
    vp_ekf_history_event_t event = {0};
    float down_position_m;
    vp_result_t result;
    if (binding == NULL || navigation == NULL || sample == NULL ||
        health == NULL || history == NULL || ekf == NULL ||
        staging_entry == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if ((int32_t)health->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        health->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!health->has_sample || health->status != VP_SENSOR_HEALTH_HEALTHY ||
        health->last_result != VP_RESULT_OK ||
        health->sample_age_us > binding->config.maximum_health_age_us) {
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        sample->header.sample_time_us != health->sample_time_us ||
        (sample->valid_fields & VP_BAROMETER_HAS_ALTITUDE) == 0U ||
        (health->last_valid_fields & VP_BAROMETER_HAS_ALTITUDE) == 0U) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (!isfinite(sample->altitude_m) ||
        fabsf(sample->altitude_m) >
            binding->config.maximum_absolute_altitude_m) {
        return VP_RESULT_DATA_INVALID;
    }
    result = vp_navigation_altitude_to_down(
        navigation, sample->altitude_m, sample->altitude_reference,
        &down_position_m);
    if (result != VP_RESULT_OK) {
        return result;
    }
    event.type = VP_EKF_HISTORY_EVENT_DOWN_POSITION;
    event.scalar_measurement = down_position_m;
    event.scalar_variance = binding->config.variance_down_m2;
    result = vp_ekf_history_apply_current_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entry);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->down_position_m = down_position_m;
    out_output->applied = true;
    return VP_RESULT_OK;
}

vp_result_t vp_barometer_ekf_binding_apply_delayed(
    vp_barometer_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_barometer_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_t *scratch_ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_barometer_ekf_binding_output_t *out_output)
{
    vp_ekf_history_event_t event = {0};
    float down_position_m;
    vp_result_t result;
    if (binding == NULL || navigation == NULL || sample == NULL ||
        health == NULL || history == NULL || ekf == NULL ||
        scratch_ekf == NULL || staging_entries == NULL ||
        out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if ((int32_t)health->status < (int32_t)VP_SENSOR_HEALTH_UNKNOWN ||
        health->status > VP_SENSOR_HEALTH_FAULT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!health->has_sample || health->status != VP_SENSOR_HEALTH_HEALTHY ||
        health->last_result != VP_RESULT_OK ||
        health->sample_age_us > binding->config.maximum_health_age_us) {
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        sample->header.sample_time_us != health->sample_time_us ||
        (sample->valid_fields & VP_BAROMETER_HAS_ALTITUDE) == 0U ||
        (health->last_valid_fields & VP_BAROMETER_HAS_ALTITUDE) == 0U) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (!isfinite(sample->altitude_m) ||
        fabsf(sample->altitude_m) >
            binding->config.maximum_absolute_altitude_m) {
        return VP_RESULT_DATA_INVALID;
    }
    result = vp_navigation_altitude_to_down(
        navigation, sample->altitude_m, sample->altitude_reference,
        &down_position_m);
    if (result != VP_RESULT_OK) {
        return result;
    }

    event.type = VP_EKF_HISTORY_EVENT_DOWN_POSITION;
    event.scalar_measurement = down_position_m;
    event.scalar_variance = binding->config.variance_down_m2;
    result = vp_ekf_history_replay_event(
        history, sample->header.sample_time_us, &event, ekf, scratch_ekf,
        staging_entries, staging_capacity);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->down_position_m = down_position_m;
    out_output->applied = true;
    return VP_RESULT_OK;
}
