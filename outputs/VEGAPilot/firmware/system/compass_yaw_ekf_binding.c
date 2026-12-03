#include "compass_yaw_ekf_binding.h"

#include <math.h>
#include <string.h>

vp_result_t vp_compass_yaw_ekf_binding_init(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_yaw_ekf_binding_config_t *config)
{
    if (binding == NULL || config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!isfinite(config->yaw_variance_rad2) ||
        config->yaw_variance_rad2 <= 0.0f ||
        config->maximum_health_age_us == 0U ||
        !isfinite(config->maximum_field_magnitude_u_t) ||
        config->maximum_field_magnitude_u_t <= 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(binding, 0, sizeof(*binding));
    binding->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_compass_yaw_ekf_binding_apply(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    float calibrated_tilt_compensated_yaw_rad,
    vp_ekf_t *ekf,
    vp_compass_yaw_ekf_binding_output_t *out_output)
{
    const vp_vec3f_t field = sample != NULL ?
        sample->magnetic_field_body_frd_u_t : (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    const float field_magnitude = hypotf(hypotf(field.x, field.y), field.z);
    vp_result_t result;
    if (binding == NULL || sample == NULL || health == NULL || ekf == NULL ||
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
        (sample->valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        (health->last_valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        sample->header.sample_time_us != health->sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(field_magnitude) || field_magnitude <= 0.0f ||
        field_magnitude > binding->config.maximum_field_magnitude_u_t ||
        !isfinite(calibrated_tilt_compensated_yaw_rad)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (sample->header.sample_time_us != ekf->last_imu_time_us) {
        return VP_RESULT_DATA_INVALID;
    }

    result = vp_ekf_update_compass_yaw_ned(
        ekf, sample->header.sample_time_us,
        calibrated_tilt_compensated_yaw_rad,
        binding->config.yaw_variance_rad2);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->yaw_rad = calibrated_tilt_compensated_yaw_rad;
    out_output->applied = true;
    return VP_RESULT_OK;
}

vp_result_t vp_compass_yaw_ekf_binding_apply_calibrated(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_heading_config_t *heading_config,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_t *ekf,
    vp_compass_yaw_ekf_binding_output_t *out_output)
{
    float yaw_rad;
    vp_result_t result;
    if (binding == NULL || heading_config == NULL || sample == NULL ||
        health == NULL || ekf == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    result = vp_compass_heading_compute(heading_config, sample, ekf, &yaw_rad);
    if (result != VP_RESULT_OK) {
        return result;
    }
    return vp_compass_yaw_ekf_binding_apply(
        binding, sample, health, yaw_rad, ekf, out_output);
}

vp_result_t vp_compass_yaw_ekf_binding_apply_recorded(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    float calibrated_tilt_compensated_yaw_rad,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_compass_yaw_ekf_binding_output_t *out_output)
{
    const vp_vec3f_t field = sample != NULL ?
        sample->magnetic_field_body_frd_u_t : (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    const float field_magnitude = hypotf(hypotf(field.x, field.y), field.z);
    vp_ekf_history_event_t event = {0};
    vp_result_t result;
    if (binding == NULL || sample == NULL || health == NULL || history == NULL ||
        ekf == NULL || staging_entry == NULL || out_output == NULL) {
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
        (sample->valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        (health->last_valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        sample->header.sample_time_us != health->sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(field_magnitude) || field_magnitude <= 0.0f ||
        field_magnitude > binding->config.maximum_field_magnitude_u_t ||
        !isfinite(calibrated_tilt_compensated_yaw_rad)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }

    event.type = VP_EKF_HISTORY_EVENT_COMPASS_YAW;
    event.scalar_measurement = calibrated_tilt_compensated_yaw_rad;
    event.scalar_variance = binding->config.yaw_variance_rad2;
    result = vp_ekf_history_apply_current_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entry);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->yaw_rad = calibrated_tilt_compensated_yaw_rad;
    out_output->applied = true;
    return VP_RESULT_OK;
}

vp_result_t vp_compass_yaw_ekf_binding_apply_calibrated_recorded(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_heading_config_t *heading_config,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_compass_yaw_ekf_binding_output_t *out_output)
{
    float yaw_rad;
    vp_result_t result;
    if (binding == NULL || heading_config == NULL || sample == NULL ||
        health == NULL || history == NULL || ekf == NULL ||
        staging_entry == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    result = vp_compass_heading_compute(heading_config, sample, ekf, &yaw_rad);
    if (result != VP_RESULT_OK) {
        return result;
    }
    return vp_compass_yaw_ekf_binding_apply_recorded(
        binding, sample, health, yaw_rad, history, ekf, staging_entry,
        out_output);
}

vp_result_t vp_compass_yaw_ekf_binding_apply_delayed(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    float calibrated_tilt_compensated_yaw_rad,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_compass_yaw_ekf_binding_output_t *out_output)
{
    const vp_vec3f_t field = sample != NULL ?
        sample->magnetic_field_body_frd_u_t : (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    const float field_magnitude = hypotf(hypotf(field.x, field.y), field.z);
    vp_ekf_history_event_t event = {0};
    vp_result_t result;

    if (binding == NULL || sample == NULL || health == NULL || history == NULL ||
        ekf == NULL || staging_entries == NULL || out_output == NULL) {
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
        (sample->valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        (health->last_valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        sample->header.sample_time_us != health->sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(field_magnitude) || field_magnitude <= 0.0f ||
        field_magnitude > binding->config.maximum_field_magnitude_u_t ||
        !isfinite(calibrated_tilt_compensated_yaw_rad)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }

    event.type = VP_EKF_HISTORY_EVENT_COMPASS_YAW;
    event.scalar_measurement = calibrated_tilt_compensated_yaw_rad;
    event.scalar_variance = binding->config.yaw_variance_rad2;
    result = vp_ekf_history_replay_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entries, staging_capacity);
    if (result != VP_RESULT_OK) {
        return result;
    }

    out_output->yaw_rad = calibrated_tilt_compensated_yaw_rad;
    out_output->applied = true;
    return VP_RESULT_OK;
}

vp_result_t vp_compass_yaw_ekf_binding_apply_calibrated_delayed(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_heading_config_t *heading_config,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_compass_yaw_ekf_binding_output_t *out_output)
{
    vp_result_t result;
    float yaw_rad;
    if (binding == NULL || heading_config == NULL || sample == NULL ||
        health == NULL || history == NULL || ekf == NULL ||
        staging_entries == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    result = vp_ekf_history_get(history, sample->header.sample_time_us,
                                &binding->history_snapshot);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (!binding->history_snapshot.has_imu_sample ||
        binding->history_snapshot.output.health != VP_EKF_HEALTH_HEALTHY ||
        binding->history_snapshot.output.sample_time_us !=
            sample->header.sample_time_us) {
        return VP_RESULT_NOT_READY;
    }
    result = vp_compass_heading_compute_with_attitude(
        heading_config, sample,
        binding->history_snapshot.output.sample_time_us,
        &binding->history_snapshot.output.nominal.attitude_body_to_ned,
        &yaw_rad);
    if (result != VP_RESULT_OK) {
        return result;
    }
    return vp_compass_yaw_ekf_binding_apply_delayed(
        binding, sample, health, yaw_rad, history, ekf, staging_entries,
        staging_capacity, out_output);
}
