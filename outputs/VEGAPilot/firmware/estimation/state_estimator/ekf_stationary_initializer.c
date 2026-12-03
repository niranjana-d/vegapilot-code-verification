#include "ekf_stationary_initializer.h"

#include <math.h>
#include <string.h>

#include "../../../math/math_utils.h"

static bool finite_vec(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static float vec_norm(vp_vec3f_t value)
{
    return sqrtf(value.x * value.x + value.y * value.y + value.z * value.z);
}

static void reset_window(vp_ekf_stationary_initializer_t *initializer)
{
    initializer->first_sample_time_us = 0U;
    initializer->last_sample_time_us = 0U;
    initializer->sample_count = 0U;
    initializer->mean_gyro = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    initializer->mean_accel = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    initializer->gyro_m2 = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    initializer->accel_m2 = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
}

void vp_ekf_stationary_initializer_reset(
    vp_ekf_stationary_initializer_t *initializer)
{
    if (initializer != NULL) {
        reset_window(initializer);
        initializer->complete = false;
    }
}

vp_result_t vp_ekf_stationary_initializer_init(
    vp_ekf_stationary_initializer_t *initializer,
    const vp_ekf_stationary_initializer_config_t *config)
{
    uint32_t i;
    if (initializer == NULL || config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (config->minimum_samples < 2U ||
        config->minimum_samples > VP_EKF_INITIALIZER_MAX_WINDOW_SAMPLES ||
        config->maximum_window_us == 0U ||
        config->maximum_sample_interval_us == 0U ||
        config->maximum_sample_interval_us > config->maximum_window_us ||
        !isfinite(config->gravity_m_s2) || config->gravity_m_s2 <= 0.0f ||
        !isfinite(config->maximum_specific_force_error_m_s2) ||
        config->maximum_specific_force_error_m_s2 <= 0.0f ||
        !isfinite(config->maximum_gyro_rate_rad_s) ||
        config->maximum_gyro_rate_rad_s <= 0.0f ||
        !isfinite(config->maximum_gyro_variance) ||
        config->maximum_gyro_variance <= 0.0f ||
        !isfinite(config->maximum_accel_variance) ||
        config->maximum_accel_variance <= 0.0f ||
        !isfinite(config->minimum_quaternion_norm) ||
        config->minimum_quaternion_norm <= 0.0f ||
        !isfinite(config->initial_yaw_rad) ||
        config->initial_yaw_rad < -VP_MATH_PI_F ||
        config->initial_yaw_rad > VP_MATH_PI_F ||
        !isfinite(config->minimum_yaw_variance_rad2) ||
        config->minimum_yaw_variance_rad2 <= 0.0f ||
        config->initial_covariance_diagonal[8] <
            config->minimum_yaw_variance_rad2) {
        return VP_RESULT_DATA_INVALID;
    }
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        if (!isfinite(config->initial_covariance_diagonal[i]) ||
            config->initial_covariance_diagonal[i] <= 0.0f) {
            return VP_RESULT_DATA_INVALID;
        }
    }
    memset(initializer, 0, sizeof(*initializer));
    initializer->config = *config;
    initializer->initialized = true;
    return VP_RESULT_OK;
}

static void update_mean_and_m2(float sample,
                               uint32_t count,
                               float *mean,
                               float *m2)
{
    const float delta = sample - *mean;
    *mean += delta / (float)count;
    *m2 += delta * (sample - *mean);
}

static void accumulate_sample(vp_ekf_stationary_initializer_t *initializer,
                              vp_vec3f_t gyro,
                              vp_vec3f_t accel)
{
    const uint32_t next_count = initializer->sample_count + 1U;
    update_mean_and_m2(gyro.x, next_count, &initializer->mean_gyro.x,
                       &initializer->gyro_m2.x);
    update_mean_and_m2(gyro.y, next_count, &initializer->mean_gyro.y,
                       &initializer->gyro_m2.y);
    update_mean_and_m2(gyro.z, next_count, &initializer->mean_gyro.z,
                       &initializer->gyro_m2.z);
    update_mean_and_m2(accel.x, next_count, &initializer->mean_accel.x,
                       &initializer->accel_m2.x);
    update_mean_and_m2(accel.y, next_count, &initializer->mean_accel.y,
                       &initializer->accel_m2.y);
    update_mean_and_m2(accel.z, next_count, &initializer->mean_accel.z,
                       &initializer->accel_m2.z);
    initializer->sample_count = next_count;
}

static bool variance_within(vp_vec3f_t m2,
                            uint32_t sample_count,
                            float maximum_variance)
{
    const float denominator = (float)(sample_count - 1U);
    return isfinite(m2.x) && isfinite(m2.y) && isfinite(m2.z) &&
           m2.x / denominator <= maximum_variance &&
           m2.y / denominator <= maximum_variance &&
           m2.z / denominator <= maximum_variance;
}

static vp_result_t make_output(
    const vp_ekf_stationary_initializer_t *initializer,
    vp_ekf_stationary_initializer_output_t *out_output)
{
    const vp_vec3f_t body_up = initializer->mean_accel;
    const float norm = vec_norm(body_up);
    vp_vec3f_t unit_body_up;
    float dot;
    vp_quatf_t tilt;
    vp_quatf_t yaw;
    vp_vec3f_t expected_accel_body;
    const vp_vec3f_t expected_accel_ned = {
        0.0f, 0.0f, -initializer->config.gravity_m_s2
    };
    float half_yaw;
    vp_result_t result;

    if (!isfinite(norm) || norm <= 0.0f ||
        fabsf(norm - initializer->config.gravity_m_s2) >
            initializer->config.maximum_specific_force_error_m_s2) {
        return VP_RESULT_DATA_INVALID;
    }
    unit_body_up = (vp_vec3f_t){
        body_up.x / norm, body_up.y / norm, body_up.z / norm
    };
    dot = unit_body_up.z * -1.0f;
    if (dot > 1.0f) dot = 1.0f;
    if (dot < -0.99f) return VP_RESULT_DATA_INVALID;
    {
        const float scale = sqrtf(2.0f * (1.0f + dot));
        const vp_vec3f_t cross = {
            -unit_body_up.y,
            unit_body_up.x,
            0.0f
        };
        tilt.w = 0.5f * scale;
        tilt.x = cross.x / scale;
        tilt.y = cross.y / scale;
        tilt.z = cross.z / scale;
    }
    half_yaw = 0.5f * initializer->config.initial_yaw_rad;
    yaw.w = cosf(half_yaw);
    yaw.x = 0.0f;
    yaw.y = 0.0f;
    yaw.z = sinf(half_yaw);
    out_output->initial_nominal.attitude_body_to_ned =
        vp_quatf_multiply(yaw, tilt);
    result = vp_quatf_normalize(
        out_output->initial_nominal.attitude_body_to_ned,
        initializer->config.minimum_quaternion_norm,
        &out_output->initial_nominal.attitude_body_to_ned);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_quatf_rotate_vector(
        vp_quatf_conjugate(
            out_output->initial_nominal.attitude_body_to_ned),
        expected_accel_ned, &expected_accel_body);
    if (result != VP_RESULT_OK) {
        return result;
    }
    out_output->initial_nominal.gyro_bias_body_rad_s =
        initializer->mean_gyro;
    out_output->initial_nominal.accel_bias_body_m_s2 = (vp_vec3f_t){
        initializer->mean_accel.x - expected_accel_body.x,
        initializer->mean_accel.y - expected_accel_body.y,
        initializer->mean_accel.z - expected_accel_body.z
    };
    if (!finite_vec(out_output->initial_nominal.gyro_bias_body_rad_s) ||
        !finite_vec(out_output->initial_nominal.accel_bias_body_m_s2)) {
        return VP_RESULT_DATA_INVALID;
    }
    for (uint32_t i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        out_output->initial_covariance_diagonal[i] =
            initializer->config.initial_covariance_diagonal[i];
    }
    out_output->initial_time_us = initializer->last_sample_time_us;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_stationary_initializer_add_sample(
    vp_ekf_stationary_initializer_t *initializer,
    const vp_imu_sample_t *sample,
    bool stationary_confirmed,
    vp_ekf_stationary_initializer_output_t *out_output)
{
    const uint32_t required_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    const vp_vec3f_t gyro = sample == NULL
        ? (vp_vec3f_t){0.0f, 0.0f, 0.0f}
        : sample->angular_rate_body_frd_rad_s;
    const vp_vec3f_t accel = sample == NULL
        ? (vp_vec3f_t){0.0f, 0.0f, 0.0f}
        : sample->acceleration_body_frd_m_s2;

    if (initializer == NULL || sample == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_output, 0, sizeof(*out_output));
    if (!initializer->initialized) {
        return VP_RESULT_NOT_READY;
    }
    if (initializer->complete) {
        return VP_RESULT_NOT_READY;
    }
    if (!stationary_confirmed) {
        reset_window(initializer);
        return VP_RESULT_NOT_READY;
    }
    if (!sample->header.timestamp_valid ||
        (sample->valid_fields & required_fields) != required_fields ||
        !finite_vec(gyro) || !finite_vec(accel) ||
        vec_norm(gyro) > initializer->config.maximum_gyro_rate_rad_s ||
        fabsf(vec_norm(accel) - initializer->config.gravity_m_s2) >
            initializer->config.maximum_specific_force_error_m_s2) {
        reset_window(initializer);
        return VP_RESULT_DATA_INVALID;
    }
    if (initializer->sample_count > 0U &&
        (sample->header.sample_time_us <= initializer->last_sample_time_us ||
         sample->header.sample_time_us - initializer->last_sample_time_us >
             initializer->config.maximum_sample_interval_us ||
         sample->header.sample_time_us - initializer->first_sample_time_us >
             initializer->config.maximum_window_us)) {
        reset_window(initializer);
        return VP_RESULT_NOT_READY;
    }
    if (initializer->sample_count == 0U) {
        initializer->first_sample_time_us = sample->header.sample_time_us;
    }
    initializer->last_sample_time_us = sample->header.sample_time_us;
    accumulate_sample(initializer, gyro, accel);

    if (initializer->sample_count < initializer->config.minimum_samples) {
        return VP_RESULT_NOT_READY;
    }
    if (!variance_within(initializer->gyro_m2, initializer->sample_count,
                         initializer->config.maximum_gyro_variance) ||
        !variance_within(initializer->accel_m2, initializer->sample_count,
                         initializer->config.maximum_accel_variance)) {
        reset_window(initializer);
        return VP_RESULT_DATA_INVALID;
    }
    if (make_output(initializer, out_output) != VP_RESULT_OK) {
        reset_window(initializer);
        return VP_RESULT_DATA_INVALID;
    }
    initializer->complete = true;
    return VP_RESULT_OK;
}
