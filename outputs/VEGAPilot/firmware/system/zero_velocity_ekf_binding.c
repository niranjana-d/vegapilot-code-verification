#include "zero_velocity_ekf_binding.h"

#include <math.h>
#include <string.h>

vp_result_t vp_zero_velocity_ekf_binding_init(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_zero_velocity_ekf_binding_config_t *config)
{
    if (binding == NULL || config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!isfinite(config->velocity_variance_m2_s2) ||
        config->velocity_variance_m2_s2 <= 0.0f ||
        !isfinite(config->gravity_m_s2) || config->gravity_m_s2 <= 0.0f ||
        !isfinite(config->maximum_gyro_rate_rad_s) ||
        config->maximum_gyro_rate_rad_s <= 0.0f ||
        !isfinite(config->maximum_specific_force_error_m_s2) ||
        config->maximum_specific_force_error_m_s2 <= 0.0f ||
        config->maximum_health_age_us == 0U) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(binding, 0, sizeof(*binding));
    binding->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_zero_velocity_ekf_binding_apply(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_imu_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    bool stationary_confirmed,
    vp_ekf_t *ekf,
    vp_zero_velocity_ekf_binding_output_t *out_output)
{
    const uint32_t required_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    vp_result_t result;
    if (binding == NULL || sample == NULL || health == NULL || ekf == NULL ||
        out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if (!stationary_confirmed) {
        return VP_RESULT_NOT_READY;
    }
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
        (sample->valid_fields & required_fields) != required_fields ||
        (health->last_valid_fields & required_fields) != required_fields ||
        sample->header.sample_time_us != health->sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(sample->angular_rate_body_frd_rad_s.x) ||
        !isfinite(sample->angular_rate_body_frd_rad_s.y) ||
        !isfinite(sample->angular_rate_body_frd_rad_s.z) ||
        !isfinite(sample->acceleration_body_frd_m_s2.x) ||
        !isfinite(sample->acceleration_body_frd_m_s2.y) ||
        !isfinite(sample->acceleration_body_frd_m_s2.z)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (hypotf(hypotf(sample->angular_rate_body_frd_rad_s.x,
                      sample->angular_rate_body_frd_rad_s.y),
               sample->angular_rate_body_frd_rad_s.z) >
            binding->config.maximum_gyro_rate_rad_s ||
        fabsf(hypotf(hypotf(sample->acceleration_body_frd_m_s2.x,
                            sample->acceleration_body_frd_m_s2.y),
                     sample->acceleration_body_frd_m_s2.z) -
              binding->config.gravity_m_s2) >
            binding->config.maximum_specific_force_error_m_s2) {
        return VP_RESULT_NOT_READY;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (sample->header.sample_time_us != ekf->last_imu_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    result = vp_ekf_update_zero_velocity_ned(
        ekf, sample->header.sample_time_us,
        binding->config.velocity_variance_m2_s2, true);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->applied = true;
    return VP_RESULT_OK;
}

vp_result_t vp_zero_velocity_ekf_binding_apply_recorded(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_imu_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    bool stationary_confirmed,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_zero_velocity_ekf_binding_output_t *out_output)
{
    const uint32_t required_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    vp_ekf_history_event_t event = {0};
    vp_result_t result;
    if (binding == NULL || sample == NULL || health == NULL || history == NULL ||
        ekf == NULL || staging_entry == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if (!stationary_confirmed) {
        return VP_RESULT_NOT_READY;
    }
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
        (sample->valid_fields & required_fields) != required_fields ||
        (health->last_valid_fields & required_fields) != required_fields ||
        sample->header.sample_time_us != health->sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(sample->angular_rate_body_frd_rad_s.x) ||
        !isfinite(sample->angular_rate_body_frd_rad_s.y) ||
        !isfinite(sample->angular_rate_body_frd_rad_s.z) ||
        !isfinite(sample->acceleration_body_frd_m_s2.x) ||
        !isfinite(sample->acceleration_body_frd_m_s2.y) ||
        !isfinite(sample->acceleration_body_frd_m_s2.z)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (hypotf(hypotf(sample->angular_rate_body_frd_rad_s.x,
                      sample->angular_rate_body_frd_rad_s.y),
               sample->angular_rate_body_frd_rad_s.z) >
            binding->config.maximum_gyro_rate_rad_s ||
        fabsf(hypotf(hypotf(sample->acceleration_body_frd_m_s2.x,
                            sample->acceleration_body_frd_m_s2.y),
                     sample->acceleration_body_frd_m_s2.z) -
              binding->config.gravity_m_s2) >
            binding->config.maximum_specific_force_error_m_s2) {
        return VP_RESULT_NOT_READY;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (sample->header.sample_time_us != ekf->last_imu_time_us) {
        return VP_RESULT_DATA_INVALID;
    }

    event.type = VP_EKF_HISTORY_EVENT_ZERO_VELOCITY;
    event.scalar_variance = binding->config.velocity_variance_m2_s2;
    result = vp_ekf_history_apply_current_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entry);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->applied = true;
    return VP_RESULT_OK;
}

static bool same_imu_sample(const vp_imu_sample_t *a,
                            const vp_imu_sample_t *b)
{
    return a->header.timestamp_valid == b->header.timestamp_valid &&
           a->header.sample_time_us == b->header.sample_time_us &&
           a->valid_fields == b->valid_fields &&
           a->angular_rate_body_frd_rad_s.x ==
               b->angular_rate_body_frd_rad_s.x &&
           a->angular_rate_body_frd_rad_s.y ==
               b->angular_rate_body_frd_rad_s.y &&
           a->angular_rate_body_frd_rad_s.z ==
               b->angular_rate_body_frd_rad_s.z &&
           a->acceleration_body_frd_m_s2.x ==
               b->acceleration_body_frd_m_s2.x &&
           a->acceleration_body_frd_m_s2.y ==
               b->acceleration_body_frd_m_s2.y &&
           a->acceleration_body_frd_m_s2.z ==
               b->acceleration_body_frd_m_s2.z;
}

vp_result_t vp_zero_velocity_ekf_binding_apply_delayed(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_imu_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    bool stationary_confirmed,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_zero_velocity_ekf_binding_output_t *out_output)
{
    const uint32_t required_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    vp_ekf_history_event_t event = {0};
    vp_result_t result;
    if (binding == NULL || sample == NULL || health == NULL || history == NULL ||
        ekf == NULL || staging_entries == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if (!stationary_confirmed) {
        return VP_RESULT_NOT_READY;
    }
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
        (sample->valid_fields & required_fields) != required_fields ||
        (health->last_valid_fields & required_fields) != required_fields ||
        sample->header.sample_time_us != health->sample_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(sample->angular_rate_body_frd_rad_s.x) ||
        !isfinite(sample->angular_rate_body_frd_rad_s.y) ||
        !isfinite(sample->angular_rate_body_frd_rad_s.z) ||
        !isfinite(sample->acceleration_body_frd_m_s2.x) ||
        !isfinite(sample->acceleration_body_frd_m_s2.y) ||
        !isfinite(sample->acceleration_body_frd_m_s2.z)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (hypotf(hypotf(sample->angular_rate_body_frd_rad_s.x,
                      sample->angular_rate_body_frd_rad_s.y),
               sample->angular_rate_body_frd_rad_s.z) >
            binding->config.maximum_gyro_rate_rad_s ||
        fabsf(hypotf(hypotf(sample->acceleration_body_frd_m_s2.x,
                            sample->acceleration_body_frd_m_s2.y),
                     sample->acceleration_body_frd_m_s2.z) -
              binding->config.gravity_m_s2) >
            binding->config.maximum_specific_force_error_m_s2) {
        return VP_RESULT_NOT_READY;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    result = vp_ekf_history_get(history, sample->header.sample_time_us,
                                &binding->history_snapshot);
    if (result != VP_RESULT_OK) {
        return result;
    }
    if (!binding->history_snapshot.has_imu_sample ||
        binding->history_snapshot.output.health != VP_EKF_HEALTH_HEALTHY ||
        binding->history_snapshot.output.sample_time_us !=
            sample->header.sample_time_us ||
        !same_imu_sample(sample,
                         &binding->history_snapshot.accepted_imu_sample)) {
        return VP_RESULT_DATA_INVALID;
    }

    event.type = VP_EKF_HISTORY_EVENT_ZERO_VELOCITY;
    event.scalar_variance = binding->config.velocity_variance_m2_s2;
    result = vp_ekf_history_replay_event(
        history, sample->header.sample_time_us, &event, ekf,
        &binding->candidate, staging_entries, staging_capacity);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->applied = true;
    return VP_RESULT_OK;
}
