#include "imu_stationarity_candidate.h"

#include <math.h>
#include <string.h>

static float norm3(vp_vec3f_t value)
{
    return hypotf(hypotf(value.x, value.y), value.z);
}

static void clear_window(vp_imu_stationarity_candidate_t *detector)
{
    detector->first_sample_time_us = 0U;
    detector->last_sample_time_us = 0U;
    detector->sample_count = 0U;
    detector->mean_gyro = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    detector->gyro_m2 = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    detector->mean_specific_force = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    detector->specific_force_m2 = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    detector->candidate = false;
}

void vp_imu_stationarity_candidate_reset(
    vp_imu_stationarity_candidate_t *detector)
{
    if (detector != NULL) {
        clear_window(detector);
    }
}

vp_result_t vp_imu_stationarity_candidate_init(
    vp_imu_stationarity_candidate_t *detector,
    const vp_imu_stationarity_candidate_config_t *config)
{
    if (detector == NULL || config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (config->minimum_samples < 2U ||
        config->minimum_samples > VP_IMU_STATIONARITY_MAX_WINDOW_SAMPLES ||
        config->maximum_window_us == 0U ||
        config->maximum_sample_interval_us == 0U ||
        config->maximum_sample_interval_us > config->maximum_window_us ||
        !isfinite(config->gravity_m_s2) || config->gravity_m_s2 <= 0.0f ||
        !isfinite(config->maximum_gyro_rate_rad_s) ||
        config->maximum_gyro_rate_rad_s <= 0.0f ||
        !isfinite(config->maximum_specific_force_error_m_s2) ||
        config->maximum_specific_force_error_m_s2 <= 0.0f ||
        !isfinite(config->maximum_gyro_variance) ||
        config->maximum_gyro_variance <= 0.0f ||
        !isfinite(config->maximum_specific_force_axis_variance) ||
        config->maximum_specific_force_axis_variance <= 0.0f) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(detector, 0, sizeof(*detector));
    detector->config = *config;
    detector->initialized = true;
    return VP_RESULT_OK;
}

static void update_scalar(float sample,
                          uint32_t count,
                          float *mean,
                          float *m2)
{
    const float delta = sample - *mean;
    *mean += delta / (float)count;
    *m2 += delta * (sample - *mean);
}

static bool variance_within(float m2, uint32_t count, float maximum)
{
    return isfinite(m2) && m2 / (float)(count - 1U) <= maximum;
}

vp_result_t vp_imu_stationarity_candidate_observe(
    vp_imu_stationarity_candidate_t *detector,
    const vp_imu_sample_t *sample,
    bool *out_candidate)
{
    const uint32_t required_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    vp_vec3f_t gyro;
    vp_vec3f_t accel;
    float force_magnitude;
    uint32_t next_count;
    if (detector == NULL || sample == NULL || out_candidate == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_candidate = false;
    if (!detector->initialized) {
        return VP_RESULT_NOT_READY;
    }
    gyro = sample->angular_rate_body_frd_rad_s;
    accel = sample->acceleration_body_frd_m_s2;
    if (!sample->header.timestamp_valid ||
        (sample->valid_fields & required_fields) != required_fields ||
        !isfinite(gyro.x) || !isfinite(gyro.y) || !isfinite(gyro.z) ||
        !isfinite(accel.x) || !isfinite(accel.y) || !isfinite(accel.z)) {
        clear_window(detector);
        return VP_RESULT_DATA_INVALID;
    }
    force_magnitude = norm3(accel);
    if (norm3(gyro) > detector->config.maximum_gyro_rate_rad_s ||
        fabsf(force_magnitude - detector->config.gravity_m_s2) >
            detector->config.maximum_specific_force_error_m_s2) {
        clear_window(detector);
        return VP_RESULT_NOT_READY;
    }
    if (detector->sample_count > 0U) {
        const vp_time_us_t time_us = sample->header.sample_time_us;
        if (time_us <= detector->last_sample_time_us ||
            time_us - detector->last_sample_time_us >
                detector->config.maximum_sample_interval_us) {
            clear_window(detector);
            return VP_RESULT_NOT_READY;
        }
        if (time_us - detector->first_sample_time_us >
            detector->config.maximum_window_us) {
            clear_window(detector);
        }
    }
    if (detector->sample_count == 0U) {
        detector->first_sample_time_us = sample->header.sample_time_us;
    }
    detector->last_sample_time_us = sample->header.sample_time_us;
    if (detector->candidate) {
        *out_candidate = true;
        return VP_RESULT_OK;
    }

    next_count = detector->sample_count + 1U;
    update_scalar(gyro.x, next_count, &detector->mean_gyro.x,
                  &detector->gyro_m2.x);
    update_scalar(gyro.y, next_count, &detector->mean_gyro.y,
                  &detector->gyro_m2.y);
    update_scalar(gyro.z, next_count, &detector->mean_gyro.z,
                  &detector->gyro_m2.z);
    update_scalar(accel.x, next_count, &detector->mean_specific_force.x,
                  &detector->specific_force_m2.x);
    update_scalar(accel.y, next_count, &detector->mean_specific_force.y,
                  &detector->specific_force_m2.y);
    update_scalar(accel.z, next_count, &detector->mean_specific_force.z,
                  &detector->specific_force_m2.z);
    detector->sample_count = next_count;
    if (detector->sample_count < detector->config.minimum_samples) {
        return VP_RESULT_NOT_READY;
    }
    if (!variance_within(detector->gyro_m2.x, detector->sample_count,
                         detector->config.maximum_gyro_variance) ||
        !variance_within(detector->gyro_m2.y, detector->sample_count,
                         detector->config.maximum_gyro_variance) ||
        !variance_within(detector->gyro_m2.z, detector->sample_count,
                         detector->config.maximum_gyro_variance) ||
        !variance_within(detector->specific_force_m2.x,
                         detector->sample_count,
                         detector->config.maximum_specific_force_axis_variance) ||
        !variance_within(detector->specific_force_m2.y,
                         detector->sample_count,
                         detector->config.maximum_specific_force_axis_variance) ||
        !variance_within(detector->specific_force_m2.z,
                         detector->sample_count,
                         detector->config.maximum_specific_force_axis_variance)) {
        clear_window(detector);
        return VP_RESULT_NOT_READY;
    }
    detector->candidate = true;
    *out_candidate = true;
    return VP_RESULT_OK;
}
