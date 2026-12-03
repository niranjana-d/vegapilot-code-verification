#include "compass_heading.h"

#include <math.h>
#include <string.h>

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static float wrap_angle(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static bool valid_config(const vp_compass_heading_config_t *config)
{
    float determinant;
    uint32_t row;
    uint32_t col;
    if (config == NULL || !finite_vec3(config->hard_iron_offset_u_t) ||
        !isfinite(config->declination_rad) ||
        !isfinite(config->minimum_horizontal_field_u_t) ||
        config->minimum_horizontal_field_u_t <= 0.0f ||
        !isfinite(config->maximum_field_magnitude_u_t) ||
        config->maximum_field_magnitude_u_t <=
            config->minimum_horizontal_field_u_t) {
        return false;
    }
    for (row = 0U; row < 3U; row++) {
        for (col = 0U; col < 3U; col++) {
            if (!isfinite(config->soft_iron_matrix[row][col])) {
                return false;
            }
        }
    }
    determinant =
        config->soft_iron_matrix[0][0] *
            (config->soft_iron_matrix[1][1] * config->soft_iron_matrix[2][2] -
             config->soft_iron_matrix[1][2] * config->soft_iron_matrix[2][1]) -
        config->soft_iron_matrix[0][1] *
            (config->soft_iron_matrix[1][0] * config->soft_iron_matrix[2][2] -
             config->soft_iron_matrix[1][2] * config->soft_iron_matrix[2][0]) +
        config->soft_iron_matrix[0][2] *
            (config->soft_iron_matrix[1][0] * config->soft_iron_matrix[2][1] -
             config->soft_iron_matrix[1][1] * config->soft_iron_matrix[2][0]);
    return isfinite(determinant) && fabsf(determinant) > 1.0e-9f;
}

vp_result_t vp_compass_heading_init(
    const vp_compass_heading_config_t *config)
{
    if (config == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return valid_config(config) ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
}

vp_result_t vp_compass_heading_config_from_profile(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile,
    float declination_rad,
    float minimum_horizontal_field_u_t,
    float maximum_field_magnitude_u_t,
    vp_compass_heading_config_t *out_config)
{
    vp_compass_heading_config_t candidate;
    uint32_t row;
    uint32_t col;
    vp_result_t result;
    if (validation == NULL || profile == NULL || out_config == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (validation->expected_kind != VP_SENSOR_CALIBRATION_MAGNETOMETER ||
        profile->kind != VP_SENSOR_CALIBRATION_MAGNETOMETER)
        return VP_RESULT_UNSUPPORTED;
    result = vp_sensor_calibration_validate(validation, profile);
    if (result != VP_RESULT_OK) return result;
    memset(&candidate, 0, sizeof(candidate));
    candidate.hard_iron_offset_u_t = profile->bias;
    for (row = 0U; row < 3U; ++row) {
        for (col = 0U; col < 3U; ++col) {
            candidate.soft_iron_matrix[row][col] = profile->correction_matrix[row][col];
        }
    }
    candidate.declination_rad = declination_rad;
    candidate.minimum_horizontal_field_u_t = minimum_horizontal_field_u_t;
    candidate.maximum_field_magnitude_u_t = maximum_field_magnitude_u_t;
    result = vp_compass_heading_init(&candidate);
    if (result != VP_RESULT_OK) return result;
    *out_config = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_compass_heading_compute(
    const vp_compass_heading_config_t *config,
    const vp_compass_sample_t *sample,
    const vp_ekf_t *ekf,
    float *out_yaw_rad)
{
    if (config == NULL || sample == NULL || ekf == NULL || out_yaw_rad == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_yaw_rad = 0.0f;
    if (!valid_config(config) || !sample->header.timestamp_valid ||
        (sample->valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        !finite_vec3(sample->magnetic_field_body_frd_u_t)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!ekf->initialized || ekf->health != VP_EKF_HEALTH_HEALTHY) {
        return VP_RESULT_NOT_READY;
    }
    if (sample->header.sample_time_us != ekf->last_imu_time_us) {
        return VP_RESULT_DATA_INVALID;
    }
    return vp_compass_heading_compute_with_attitude(
        config, sample, ekf->last_imu_time_us,
        &ekf->nominal.attitude_body_to_ned, out_yaw_rad);
}

vp_result_t vp_compass_heading_compute_with_attitude(
    const vp_compass_heading_config_t *config,
    const vp_compass_sample_t *sample,
    vp_time_us_t attitude_time_us,
    const vp_quatf_t *attitude_body_to_ned,
    float *out_yaw_rad)
{
    const vp_vec3f_t raw = sample != NULL ? sample->magnetic_field_body_frd_u_t :
                                           (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    vp_vec3f_t centered;
    vp_vec3f_t calibrated;
    vp_quatf_t q;
    float quaternion_norm_squared;
    float sin_pitch;
    float pitch;
    float roll;
    float horizontal_x;
    float horizontal_y;
    float field_magnitude;
    uint32_t row;
    uint32_t col;

    if (config == NULL || sample == NULL || attitude_body_to_ned == NULL ||
        out_yaw_rad == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_yaw_rad = 0.0f;
    if (!valid_config(config)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!sample->header.timestamp_valid ||
        sample->header.sample_time_us != attitude_time_us ||
        (sample->valid_fields & VP_COMPASS_HAS_FIELD) == 0U ||
        !finite_vec3(raw)) {
        return VP_RESULT_DATA_INVALID;
    }
    centered.x = raw.x - config->hard_iron_offset_u_t.x;
    centered.y = raw.y - config->hard_iron_offset_u_t.y;
    centered.z = raw.z - config->hard_iron_offset_u_t.z;
    {
        const float input[3] = {centered.x, centered.y, centered.z};
        float *output[3] = {&calibrated.x, &calibrated.y, &calibrated.z};
        for (row = 0U; row < 3U; row++) {
            *output[row] = 0.0f;
            for (col = 0U; col < 3U; col++) {
                *output[row] += config->soft_iron_matrix[row][col] * input[col];
            }
        }
    }
    field_magnitude = hypotf(hypotf(calibrated.x, calibrated.y), calibrated.z);
    if (!finite_vec3(calibrated) || !isfinite(field_magnitude) ||
        field_magnitude > config->maximum_field_magnitude_u_t) {
        return VP_RESULT_DATA_INVALID;
    }

    q = *attitude_body_to_ned;
    quaternion_norm_squared = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!isfinite(quaternion_norm_squared) ||
        fabsf(quaternion_norm_squared - 1.0f) > 1.0e-3f) {
        return VP_RESULT_DATA_INVALID;
    }
    sin_pitch = 2.0f * (q.w * q.y - q.z * q.x);
    if (!isfinite(sin_pitch) || fabsf(sin_pitch) >= 1.0f) {
        return VP_RESULT_NOT_READY;
    }
    pitch = asinf(sin_pitch);
    roll = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                  1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    if (!isfinite(pitch) || !isfinite(roll)) {
        return VP_RESULT_NOT_READY;
    }

    horizontal_x = cosf(pitch) * calibrated.x +
        sinf(pitch) * (sinf(roll) * calibrated.y +
                       cosf(roll) * calibrated.z);
    horizontal_y = cosf(roll) * calibrated.y - sinf(roll) * calibrated.z;
    if (!isfinite(horizontal_x) || !isfinite(horizontal_y) ||
        hypotf(horizontal_x, horizontal_y) <
            config->minimum_horizontal_field_u_t) {
        return VP_RESULT_NOT_READY;
    }

    *out_yaw_rad = wrap_angle(config->declination_rad -
                              atan2f(horizontal_y, horizontal_x));
    return isfinite(*out_yaw_rad) ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
}
