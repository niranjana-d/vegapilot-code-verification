#include "ekf.h"

#include <math.h>
#include <string.h>

#include "../../../math/math_utils.h"

#define VP_EKF_POS_OFFSET 0U
#define VP_EKF_VEL_OFFSET 3U
#define VP_EKF_ATT_OFFSET 6U
#define VP_EKF_GYRO_BIAS_OFFSET 9U
#define VP_EKF_ACCEL_BIAS_OFFSET 12U

static bool finite_vec3(const vp_vec3f_t v)
{
    return vp_math_f32_is_finite(v.x) && vp_math_f32_is_finite(v.y) &&
           vp_math_f32_is_finite(v.z);
}

static bool finite_nominal(const vp_ekf_nominal_state_t *nominal)
{
    const vp_quatf_t q = nominal->attitude_body_to_ned;
    const float norm_squared = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    return finite_vec3(nominal->position_ned_m) &&
           finite_vec3(nominal->velocity_ned_m_s) &&
           finite_vec3(nominal->gyro_bias_body_rad_s) &&
           finite_vec3(nominal->accel_bias_body_m_s2) &&
           vp_math_f32_is_finite(q.w) && vp_math_f32_is_finite(q.x) &&
           vp_math_f32_is_finite(q.y) && vp_math_f32_is_finite(q.z) &&
           vp_math_f32_is_finite(norm_squared) &&
           fabsf(norm_squared - 1.0f) <= 1.0e-3f;
}

static float norm_vec3(vp_vec3f_t value)
{
    return hypotf(hypotf(value.x, value.y), value.z);
}

static bool nominal_within_bounds(const vp_ekf_config_t *config,
                                  const vp_ekf_nominal_state_t *nominal)
{
    return finite_nominal(nominal) &&
           norm_vec3(nominal->position_ned_m) <= config->maximum_position_norm_m &&
           norm_vec3(nominal->velocity_ned_m_s) <= config->maximum_velocity_norm_m_s &&
           norm_vec3(nominal->gyro_bias_body_rad_s) <=
               config->maximum_gyro_bias_norm_rad_s &&
           norm_vec3(nominal->accel_bias_body_m_s2) <=
               config->maximum_accel_bias_norm_m_s2;
}

static bool valid_config(const vp_ekf_config_t *config)
{
    uint32_t i;
    if (config == 0 || !vp_math_f32_is_finite(config->gravity_m_s2) ||
        config->gravity_m_s2 <= 0.0f || config->maximum_imu_dt_us == 0U ||
        !vp_math_f32_is_finite(config->gyro_noise_variance) ||
        config->gyro_noise_variance < 0.0f ||
        !vp_math_f32_is_finite(config->accel_noise_variance) ||
        config->accel_noise_variance < 0.0f ||
        !vp_math_f32_is_finite(config->gyro_bias_walk_variance) ||
        config->gyro_bias_walk_variance < 0.0f ||
        !vp_math_f32_is_finite(config->accel_bias_walk_variance) ||
        config->accel_bias_walk_variance < 0.0f ||
        !vp_math_f32_is_finite(config->minimum_quaternion_norm) ||
        config->minimum_quaternion_norm <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_covariance_asymmetry) ||
        config->maximum_covariance_asymmetry <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_imu_angular_rate_rad_s) ||
        config->maximum_imu_angular_rate_rad_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_imu_specific_force_m_s2) ||
        config->maximum_imu_specific_force_m_s2 <= 0.0f ||
        !vp_math_f32_is_finite(
            config->maximum_gnss_position_innovation_squared) ||
        config->maximum_gnss_position_innovation_squared <= 0.0f ||
        !vp_math_f32_is_finite(
            config->maximum_gnss_velocity_innovation_squared) ||
        config->maximum_gnss_velocity_innovation_squared <= 0.0f ||
        !vp_math_f32_is_finite(
            config->maximum_baro_altitude_innovation_squared) ||
        config->maximum_baro_altitude_innovation_squared <= 0.0f ||
        !vp_math_f32_is_finite(
            config->maximum_stationary_velocity_innovation_squared) ||
        config->maximum_stationary_velocity_innovation_squared <= 0.0f ||
        !vp_math_f32_is_finite(
            config->maximum_compass_yaw_innovation_squared) ||
        config->maximum_compass_yaw_innovation_squared <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_position_norm_m) ||
        config->maximum_position_norm_m <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_velocity_norm_m_s) ||
        config->maximum_velocity_norm_m_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_gyro_bias_norm_rad_s) ||
        config->maximum_gyro_bias_norm_rad_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_accel_bias_norm_m_s2) ||
        config->maximum_accel_bias_norm_m_s2 <= 0.0f) {
        return false;
    }
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        if (!vp_math_f32_is_finite(config->maximum_covariance_diagonal[i]) ||
            config->maximum_covariance_diagonal[i] <= 0.0f) {
            return false;
        }
    }
    return true;
}

static bool covariance_valid_and_symmetrize(
    const vp_ekf_config_t *config,
    float covariance[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE],
    float factor[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE])
{
    uint32_t row;
    uint32_t col;
    uint32_t k;
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = row; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            float a = covariance[row][col];
            float b = covariance[col][row];
            float asymmetry;
            float average;
            if (!vp_math_f32_is_finite(a) || !vp_math_f32_is_finite(b)) {
                return false;
            }
            asymmetry = fabsf(a - b);
            if (!vp_math_f32_is_finite(asymmetry) ||
                asymmetry > config->maximum_covariance_asymmetry) {
                return false;
            }
            average = 0.5f * a + 0.5f * b;
            covariance[row][col] = average;
            covariance[col][row] = average;
        }
        if (covariance[row][row] <= 0.0f ||
            covariance[row][row] > config->maximum_covariance_diagonal[row]) {
            return false;
        }
    }

    /* Positive diagonals alone do not guarantee a valid covariance. */
    memset(factor, 0,
           sizeof(float) * VP_EKF_ERROR_STATE_SIZE * VP_EKF_ERROR_STATE_SIZE);
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col <= row; col++) {
            float residual = covariance[row][col];
            for (k = 0U; k < col; k++) {
                residual -= factor[row][k] * factor[col][k];
            }
            if (!vp_math_f32_is_finite(residual)) {
                return false;
            }
            if (row == col) {
                if (residual <= 0.0f) {
                    return false;
                }
                factor[row][col] = sqrtf(residual);
            } else {
                factor[row][col] = residual / factor[col][col];
            }
            if (!vp_math_f32_is_finite(factor[row][col])) {
                return false;
            }
        }
    }
    return true;
}

static void make_rotation_matrix(vp_quatf_t q, float rotation[3][3])
{
    const vp_vec3f_t axes[3] = {
        {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f},
    };
    uint32_t column;
    for (column = 0U; column < 3U; column++) {
        vp_vec3f_t result = {0.0f, 0.0f, 0.0f};
        (void)vp_quatf_rotate_vector(q, axes[column], &result);
        rotation[0][column] = result.x;
        rotation[1][column] = result.y;
        rotation[2][column] = result.z;
    }
}

static vp_result_t integrate_attitude(vp_quatf_t attitude,
                                      vp_vec3f_t angular_rate,
                                      float dt_s,
                                      float minimum_norm,
                                      vp_quatf_t *out_attitude)
{
    const float angle = sqrtf(vp_vec3f_dot(angular_rate, angular_rate)) * dt_s;
    vp_quatf_t delta;
    vp_quatf_t result;
    if (!vp_math_f32_is_finite(angle) || out_attitude == 0) {
        return VP_RESULT_DATA_INVALID;
    }
    if (angle < 1.0e-6f) {
        delta.w = 1.0f;
        delta.x = 0.5f * angular_rate.x * dt_s;
        delta.y = 0.5f * angular_rate.y * dt_s;
        delta.z = 0.5f * angular_rate.z * dt_s;
    } else {
        const float half_angle = 0.5f * angle;
        const float scale = sinf(half_angle) / angle;
        delta.w = cosf(half_angle);
        delta.x = angular_rate.x * dt_s * scale;
        delta.y = angular_rate.y * dt_s * scale;
        delta.z = angular_rate.z * dt_s * scale;
    }
    result = vp_quatf_multiply(attitude, delta);
    return vp_quatf_normalize(result, minimum_norm, out_attitude);
}

vp_result_t vp_ekf_initialize(
    const vp_ekf_config_t *config,
    const vp_ekf_nominal_state_t *initial_nominal,
    const float initial_covariance_diagonal[VP_EKF_ERROR_STATE_SIZE],
    const vp_time_us_t initial_time_us,
    vp_ekf_t *out_ekf)
{
    vp_quatf_t normalized_attitude;
    vp_ekf_nominal_state_t normalized_nominal;
    uint32_t i;
    if (!valid_config(config) || initial_nominal == 0 ||
        initial_covariance_diagonal == 0 || out_ekf == 0 ||
        !finite_vec3(initial_nominal->position_ned_m) ||
        !finite_vec3(initial_nominal->velocity_ned_m_s) ||
        !finite_vec3(initial_nominal->gyro_bias_body_rad_s) ||
        !finite_vec3(initial_nominal->accel_bias_body_m_s2)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    if (vp_quatf_normalize(initial_nominal->attitude_body_to_ned,
                           config->minimum_quaternion_norm,
                           &normalized_attitude) !=
        VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    normalized_nominal = *initial_nominal;
    normalized_nominal.attitude_body_to_ned = normalized_attitude;
    if (!nominal_within_bounds(config, &normalized_nominal)) {
        return VP_RESULT_DATA_INVALID;
    }
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        const float variance = initial_covariance_diagonal[i];
        if (!vp_math_f32_is_finite(variance) || variance <= 0.0f ||
            variance > config->maximum_covariance_diagonal[i]) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
    }
    memset(out_ekf, 0, sizeof(*out_ekf));
    out_ekf->config = *config;
    out_ekf->nominal = normalized_nominal;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        out_ekf->covariance[i][i] = initial_covariance_diagonal[i];
    }
    out_ekf->last_imu_time_us = initial_time_us;
    out_ekf->health = VP_EKF_HEALTH_HEALTHY;
    out_ekf->initialized = true;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_predict_imu(vp_ekf_t *ekf,
                               const vp_imu_sample_t *imu_sample)
{
    float dt_s;
    float (*transition)[VP_EKF_ERROR_STATE_SIZE];
    float (*intermediate)[VP_EKF_ERROR_STATE_SIZE];
    float (*propagated)[VP_EKF_ERROR_STATE_SIZE];
    vp_ekf_nominal_state_t next_nominal;
    vp_vec3f_t corrected_gyro;
    vp_vec3f_t specific_force;
    vp_vec3f_t acceleration_ned;
    uint64_t delta_us;
    uint32_t row;
    uint32_t col;
    uint32_t k;

    if (ekf == 0 || imu_sample == 0 || !ekf->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    transition = ekf->transition;
    intermediate = ekf->intermediate;
    propagated = ekf->propagated;
    if (ekf->health == VP_EKF_HEALTH_FAULT) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!nominal_within_bounds(&ekf->config, &ekf->nominal)) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }
    if (!imu_sample->header.timestamp_valid ||
        (imu_sample->valid_fields & (VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL)) !=
            (VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL) ||
        imu_sample->header.sample_time_us <= ekf->last_imu_time_us) {
        if (ekf->rejected_imu_samples < UINT32_MAX) {
            ekf->rejected_imu_samples++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    delta_us = imu_sample->header.sample_time_us - ekf->last_imu_time_us;
    if (delta_us > ekf->config.maximum_imu_dt_us) {
        if (ekf->rejected_imu_samples < UINT32_MAX) {
            ekf->rejected_imu_samples++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    if (!finite_vec3(imu_sample->angular_rate_body_frd_rad_s) ||
        !finite_vec3(imu_sample->acceleration_body_frd_m_s2) ||
        norm_vec3(imu_sample->angular_rate_body_frd_rad_s) >
            ekf->config.maximum_imu_angular_rate_rad_s ||
        norm_vec3(imu_sample->acceleration_body_frd_m_s2) >
            ekf->config.maximum_imu_specific_force_m_s2) {
        if (ekf->rejected_imu_samples < UINT32_MAX) {
            ekf->rejected_imu_samples++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    dt_s = (float)delta_us * 1.0e-6f;
    memset(transition, 0, sizeof(ekf->transition));
    memset(intermediate, 0, sizeof(ekf->intermediate));
    memset(propagated, 0, sizeof(ekf->propagated));
    corrected_gyro = vp_vec3f_subtract(
        imu_sample->angular_rate_body_frd_rad_s,
        ekf->nominal.gyro_bias_body_rad_s);
    specific_force = vp_vec3f_subtract(
        imu_sample->acceleration_body_frd_m_s2,
        ekf->nominal.accel_bias_body_m_s2);
    next_nominal = ekf->nominal;
    if (integrate_attitude(next_nominal.attitude_body_to_ned, corrected_gyro,
                           dt_s, ekf->config.minimum_quaternion_norm,
                           &next_nominal.attitude_body_to_ned) != VP_RESULT_OK) {
        if (ekf->rejected_imu_samples < UINT32_MAX) {
            ekf->rejected_imu_samples++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    if (!finite_vec3(corrected_gyro) || !finite_vec3(specific_force) ||
        !vp_math_f32_is_finite(next_nominal.attitude_body_to_ned.w) ||
        !vp_math_f32_is_finite(next_nominal.attitude_body_to_ned.x) ||
        !vp_math_f32_is_finite(next_nominal.attitude_body_to_ned.y) ||
        !vp_math_f32_is_finite(next_nominal.attitude_body_to_ned.z)) {
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    acceleration_ned = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    if (vp_quatf_rotate_vector(next_nominal.attitude_body_to_ned,
                               specific_force, &acceleration_ned) !=
        VP_RESULT_OK) {
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    acceleration_ned.z += ekf->config.gravity_m_s2;
    next_nominal.position_ned_m = vp_vec3f_add(
        next_nominal.position_ned_m,
        vp_vec3f_add(vp_vec3f_scale(next_nominal.velocity_ned_m_s, dt_s),
                     vp_vec3f_scale(acceleration_ned,
                                    0.5f * dt_s * dt_s)));
    next_nominal.velocity_ned_m_s = vp_vec3f_add(
        next_nominal.velocity_ned_m_s,
        vp_vec3f_scale(acceleration_ned, dt_s));
    if (!nominal_within_bounds(&ekf->config, &next_nominal)) {
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }

    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        transition[row][row] = 1.0f;
    }
    for (row = 0U; row < 3U; row++) {
        transition[VP_EKF_POS_OFFSET + row][VP_EKF_VEL_OFFSET + row] = dt_s;
    }
    make_rotation_matrix(next_nominal.attitude_body_to_ned, rotation);
    {
        const float f[3] = {specific_force.x, specific_force.y,
                            specific_force.z};
        float skew[3][3] = {{0.0f, -f[2], f[1]},
                            {f[2], 0.0f, -f[0]},
                            {-f[1], f[0], 0.0f}};
        for (row = 0U; row < 3U; row++) {
            for (col = 0U; col < 3U; col++) {
                float theta_term = 0.0f;
                float accel_bias_term = 0.0f;
                for (k = 0U; k < 3U; k++) {
                    theta_term -= rotation[row][k] * skew[k][col] * dt_s;
                    accel_bias_term -= rotation[row][k] * dt_s;
                }
                transition[VP_EKF_VEL_OFFSET + row][VP_EKF_ATT_OFFSET + col] =
                    theta_term;
                transition[VP_EKF_VEL_OFFSET + row]
                           [VP_EKF_ACCEL_BIAS_OFFSET + col] = accel_bias_term;
                transition[VP_EKF_POS_OFFSET + row][VP_EKF_ATT_OFFSET + col] =
                    0.5f * theta_term * dt_s;
                transition[VP_EKF_POS_OFFSET + row]
                           [VP_EKF_ACCEL_BIAS_OFFSET + col] =
                    0.5f * accel_bias_term * dt_s;
            }
        }
    }
    for (row = 0U; row < 3U; row++) {
        transition[VP_EKF_ATT_OFFSET + row][VP_EKF_GYRO_BIAS_OFFSET + row] =
            -dt_s;
    }

    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            for (k = 0U; k < VP_EKF_ERROR_STATE_SIZE; k++) {
                intermediate[row][col] +=
                    transition[row][k] * ekf->covariance[k][col];
            }
        }
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            for (k = 0U; k < VP_EKF_ERROR_STATE_SIZE; k++) {
                propagated[row][col] +=
                    intermediate[row][k] * transition[col][k];
            }
        }
    }
    for (row = 0U; row < 3U; row++) {
        const float accel_q = ekf->config.accel_noise_variance;
        propagated[VP_EKF_POS_OFFSET + row][VP_EKF_POS_OFFSET + row] +=
            accel_q * dt_s * dt_s * dt_s / 3.0f;
        propagated[VP_EKF_POS_OFFSET + row][VP_EKF_VEL_OFFSET + row] +=
            accel_q * dt_s * dt_s / 2.0f;
        propagated[VP_EKF_VEL_OFFSET + row][VP_EKF_POS_OFFSET + row] +=
            accel_q * dt_s * dt_s / 2.0f;
        propagated[VP_EKF_VEL_OFFSET + row][VP_EKF_VEL_OFFSET + row] +=
            accel_q * dt_s;
        propagated[VP_EKF_ATT_OFFSET + row][VP_EKF_ATT_OFFSET + row] +=
            ekf->config.gyro_noise_variance * dt_s;
        propagated[VP_EKF_GYRO_BIAS_OFFSET + row]
                   [VP_EKF_GYRO_BIAS_OFFSET + row] +=
            ekf->config.gyro_bias_walk_variance * dt_s;
        propagated[VP_EKF_ACCEL_BIAS_OFFSET + row]
                   [VP_EKF_ACCEL_BIAS_OFFSET + row] +=
            ekf->config.accel_bias_walk_variance * dt_s;
    }
    if (!covariance_valid_and_symmetrize(&ekf->config, propagated,
                                         ekf->covariance_factor)) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }

    ekf->nominal = next_nominal;
    memcpy(ekf->covariance, propagated, sizeof(ekf->covariance));
    ekf->last_imu_time_us = imu_sample->header.sample_time_us;
    ekf->last_accepted_imu_sample = *imu_sample;
    ekf->has_last_accepted_imu_sample = true;
    ekf->health = VP_EKF_HEALTH_HEALTHY;
    return VP_RESULT_OK;
}

static vp_result_t inject_position_error(
    vp_ekf_nominal_state_t *nominal,
    const float correction[VP_EKF_ERROR_STATE_SIZE],
    float minimum_quaternion_norm)
{
    vp_quatf_t delta;
    vp_quatf_t corrected;
    nominal->position_ned_m.x += correction[VP_EKF_POS_OFFSET];
    nominal->position_ned_m.y += correction[VP_EKF_POS_OFFSET + 1U];
    nominal->position_ned_m.z += correction[VP_EKF_POS_OFFSET + 2U];
    nominal->velocity_ned_m_s.x += correction[VP_EKF_VEL_OFFSET];
    nominal->velocity_ned_m_s.y += correction[VP_EKF_VEL_OFFSET + 1U];
    nominal->velocity_ned_m_s.z += correction[VP_EKF_VEL_OFFSET + 2U];
    delta.w = 1.0f;
    delta.x = 0.5f * correction[VP_EKF_ATT_OFFSET];
    delta.y = 0.5f * correction[VP_EKF_ATT_OFFSET + 1U];
    delta.z = 0.5f * correction[VP_EKF_ATT_OFFSET + 2U];
    corrected = vp_quatf_multiply(nominal->attitude_body_to_ned, delta);
    if (vp_quatf_normalize(corrected, minimum_quaternion_norm,
                           &nominal->attitude_body_to_ned) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }
    nominal->gyro_bias_body_rad_s.x += correction[VP_EKF_GYRO_BIAS_OFFSET];
    nominal->gyro_bias_body_rad_s.y += correction[VP_EKF_GYRO_BIAS_OFFSET + 1U];
    nominal->gyro_bias_body_rad_s.z += correction[VP_EKF_GYRO_BIAS_OFFSET + 2U];
    nominal->accel_bias_body_m_s2.x += correction[VP_EKF_ACCEL_BIAS_OFFSET];
    nominal->accel_bias_body_m_s2.y += correction[VP_EKF_ACCEL_BIAS_OFFSET + 1U];
    nominal->accel_bias_body_m_s2.z += correction[VP_EKF_ACCEL_BIAS_OFFSET + 2U];
    return finite_nominal(nominal) ? VP_RESULT_OK : VP_RESULT_DATA_INVALID;
}

static vp_result_t update_ned_vector(vp_ekf_t *ekf,
                                     vp_time_us_t measurement_time_us,
                                     vp_vec3f_t measurement_vector,
                                     vp_vec3f_t variance_vector,
                                     uint32_t observed_offset,
                                     uint32_t axis_mask,
                                     float innovation_gate,
                                     uint32_t *rejected_counter)
{
    const float measurement[3] = {measurement_vector.x, measurement_vector.y,
                                  measurement_vector.z};
    const float variance[3] = {variance_vector.x, variance_vector.y,
                               variance_vector.z};
    vp_ekf_nominal_state_t candidate_nominal;
    float (*candidate_covariance)[VP_EKF_ERROR_STATE_SIZE];
    float (*transform)[VP_EKF_ERROR_STATE_SIZE];
    float (*updated)[VP_EKF_ERROR_STATE_SIZE];
    float gain[VP_EKF_ERROR_STATE_SIZE];
    float correction[VP_EKF_ERROR_STATE_SIZE];
    uint32_t axis;
    uint32_t row;
    uint32_t col;
    uint32_t k;

    if (ekf == NULL || !ekf->initialized ||
        !finite_vec3(measurement_vector) || !finite_vec3(variance_vector) ||
        (observed_offset != VP_EKF_POS_OFFSET &&
         observed_offset != VP_EKF_VEL_OFFSET) ||
        axis_mask == 0U || (axis_mask & ~0x7U) != 0U ||
        !vp_math_f32_is_finite(innovation_gate) || innovation_gate <= 0.0f ||
        rejected_counter == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (ekf->health == VP_EKF_HEALTH_FAULT) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!nominal_within_bounds(&ekf->config, &ekf->nominal)) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }
    if (measurement_time_us != ekf->last_imu_time_us ||
        ((axis_mask & 0x1U) != 0U && variance[0] <= 0.0f) ||
        ((axis_mask & 0x2U) != 0U && variance[1] <= 0.0f) ||
        ((axis_mask & 0x4U) != 0U && variance[2] <= 0.0f)) {
        if (*rejected_counter < UINT32_MAX) {
            (*rejected_counter)++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }

    candidate_covariance = ekf->measurement_covariance;
    transform = ekf->transition;
    updated = ekf->propagated;
    memcpy(candidate_covariance, ekf->covariance, sizeof(ekf->covariance));
    candidate_nominal = ekf->nominal;

    for (axis = 0U; axis < 3U; axis++) {
        if ((axis_mask & (1U << axis)) == 0U) {
            continue;
        }
        const uint32_t observed_index = observed_offset + axis;
        const float residual = measurement[axis] -
            (observed_offset == VP_EKF_POS_OFFSET
                 ? (axis == 0U ? candidate_nominal.position_ned_m.x :
                    axis == 1U ? candidate_nominal.position_ned_m.y :
                                 candidate_nominal.position_ned_m.z)
                 : (axis == 0U ? candidate_nominal.velocity_ned_m_s.x :
                    axis == 1U ? candidate_nominal.velocity_ned_m_s.y :
                                 candidate_nominal.velocity_ned_m_s.z));
        const float innovation_variance =
            candidate_covariance[observed_index][observed_index] + variance[axis];
        float normalized_innovation;
        if (!vp_math_f32_is_finite(residual) ||
            !vp_math_f32_is_finite(innovation_variance) ||
            innovation_variance <= 0.0f) {
            ekf->health = VP_EKF_HEALTH_FAULT;
            return VP_RESULT_DATA_INVALID;
        }
        normalized_innovation = residual * residual / innovation_variance;
        if (!vp_math_f32_is_finite(normalized_innovation) ||
            normalized_innovation > innovation_gate) {
            if (*rejected_counter < UINT32_MAX) {
                (*rejected_counter)++;
            }
            ekf->health = VP_EKF_HEALTH_DEGRADED;
            return VP_RESULT_DATA_INVALID;
        }

        for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
            gain[row] = candidate_covariance[row][observed_index] /
                        innovation_variance;
            correction[row] = gain[row] * residual;
        }
        if (inject_position_error(&candidate_nominal, correction,
                                  ekf->config.minimum_quaternion_norm) !=
                VP_RESULT_OK ||
            !nominal_within_bounds(&ekf->config, &candidate_nominal)) {
            ekf->health = VP_EKF_HEALTH_FAULT;
            return VP_RESULT_DATA_INVALID;
        }

        memset(transform, 0, sizeof(ekf->transition));
        for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
            transform[row][row] = 1.0f;
            transform[row][observed_index] -= gain[row];
        }
        memset(updated, 0, sizeof(ekf->propagated));
        for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
            for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
                for (k = 0U; k < VP_EKF_ERROR_STATE_SIZE; k++) {
                    updated[row][col] += transform[row][k] *
                                         candidate_covariance[k][col];
                }
            }
        }
        for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
            for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
                float joseph = 0.0f;
                for (k = 0U; k < VP_EKF_ERROR_STATE_SIZE; k++) {
                    joseph += updated[row][k] * transform[col][k];
                }
                candidate_covariance[row][col] = joseph +
                    gain[row] * variance[axis] * gain[col];
            }
        }
        if (!covariance_valid_and_symmetrize(&ekf->config,
                                              candidate_covariance,
                                              ekf->covariance_factor)) {
            ekf->health = VP_EKF_HEALTH_FAULT;
            return VP_RESULT_DATA_INVALID;
        }
    }

    ekf->nominal = candidate_nominal;
    memcpy(ekf->covariance, candidate_covariance, sizeof(ekf->covariance));
    ekf->health = VP_EKF_HEALTH_HEALTHY;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_update_position_ned(vp_ekf_t *ekf,
                                       vp_time_us_t measurement_time_us,
                                       vp_vec3f_t position_ned_m,
                                       vp_vec3f_t variance_ned_m2)
{
    if (ekf == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return update_ned_vector(ekf, measurement_time_us, position_ned_m,
                             variance_ned_m2, VP_EKF_POS_OFFSET, 0x7U,
                             ekf->config.maximum_gnss_position_innovation_squared,
                             &ekf->rejected_gnss_position_updates);
}

vp_result_t vp_ekf_update_velocity_ned(vp_ekf_t *ekf,
                                       vp_time_us_t measurement_time_us,
                                       vp_vec3f_t velocity_ned_m_s,
                                       vp_vec3f_t variance_ned_m_s2)
{
    if (ekf == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return update_ned_vector(ekf, measurement_time_us, velocity_ned_m_s,
                             variance_ned_m_s2, VP_EKF_VEL_OFFSET, 0x7U,
                             ekf->config.maximum_gnss_velocity_innovation_squared,
                             &ekf->rejected_gnss_velocity_updates);
}

vp_result_t vp_ekf_update_zero_velocity_ned(
    vp_ekf_t *ekf,
    vp_time_us_t measurement_time_us,
    float variance_m2_s2,
    bool stationary_confirmed)
{
    const vp_vec3f_t zero_velocity = {0.0f, 0.0f, 0.0f};
    const vp_vec3f_t variance = {
        variance_m2_s2, variance_m2_s2, variance_m2_s2
    };
    if (ekf == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!stationary_confirmed) {
        return VP_RESULT_NOT_READY;
    }
    return update_ned_vector(
        ekf, measurement_time_us, zero_velocity, variance, VP_EKF_VEL_OFFSET,
        0x7U, ekf->config.maximum_stationary_velocity_innovation_squared,
        &ekf->rejected_stationary_velocity_updates);
}

vp_result_t vp_ekf_update_down_position_ned(vp_ekf_t *ekf,
                                           vp_time_us_t measurement_time_us,
                                           float down_position_m,
                                           float variance_down_m2)
{
    const vp_vec3f_t measurement = {0.0f, 0.0f, down_position_m};
    const vp_vec3f_t variance = {1.0f, 1.0f, variance_down_m2};
    if (ekf == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return update_ned_vector(
        ekf, measurement_time_us, measurement, variance, VP_EKF_POS_OFFSET,
        0x4U, ekf->config.maximum_baro_altitude_innovation_squared,
        &ekf->rejected_baro_altitude_updates);
}

static float wrap_angle_rad(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

vp_result_t vp_ekf_update_compass_yaw_ned(vp_ekf_t *ekf,
                                          vp_time_us_t measurement_time_us,
                                          float yaw_rad,
                                          float variance_rad2)
{
    float h[VP_EKF_ERROR_STATE_SIZE] = {0.0f};
    float gain[VP_EKF_ERROR_STATE_SIZE];
    float correction[VP_EKF_ERROR_STATE_SIZE] = {0.0f};
    float (*candidate_covariance)[VP_EKF_ERROR_STATE_SIZE];
    float (*transform)[VP_EKF_ERROR_STATE_SIZE];
    float (*updated)[VP_EKF_ERROR_STATE_SIZE];
    vp_ekf_nominal_state_t candidate_nominal;
    const vp_quatf_t q = ekf != NULL ? ekf->nominal.attitude_body_to_ned :
                                      (vp_quatf_t){0.0f, 0.0f, 0.0f, 0.0f};
    const float sin_pitch = 2.0f * (q.w * q.y - q.z * q.x);
    const float cos_pitch_squared = 1.0f - sin_pitch * sin_pitch;
    float cos_pitch;
    float roll;
    float residual;
    float predicted_yaw;
    float innovation_variance;
    float normalized_innovation;
    uint32_t row;
    uint32_t col;
    uint32_t k;

    if (ekf == NULL || !ekf->initialized || !isfinite(yaw_rad) ||
        !isfinite(variance_rad2) || variance_rad2 <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (ekf->health == VP_EKF_HEALTH_FAULT) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!nominal_within_bounds(&ekf->config, &ekf->nominal)) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }
    if (measurement_time_us != ekf->last_imu_time_us) {
        if (ekf->rejected_compass_yaw_updates < UINT32_MAX) {
            ekf->rejected_compass_yaw_updates++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }
    if (!isfinite(cos_pitch_squared) || cos_pitch_squared <= 1.0e-6f) {
        if (ekf->rejected_compass_yaw_updates < UINT32_MAX) {
            ekf->rejected_compass_yaw_updates++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_NOT_READY;
    }
    cos_pitch = sqrtf(cos_pitch_squared);
    roll = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                  1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    if (!isfinite(roll) || !isfinite(cos_pitch)) {
        if (ekf->rejected_compass_yaw_updates < UINT32_MAX) {
            ekf->rejected_compass_yaw_updates++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_NOT_READY;
    }

    h[VP_EKF_ATT_OFFSET + 1U] = sinf(roll) / cos_pitch;
    h[VP_EKF_ATT_OFFSET + 2U] = cosf(roll) / cos_pitch;
    predicted_yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y),
                           1.0f - 2.0f * (q.y * q.y + q.z * q.z));
    residual = wrap_angle_rad(yaw_rad - predicted_yaw);
    innovation_variance = variance_rad2;
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            innovation_variance += h[row] * ekf->covariance[row][col] * h[col];
        }
    }
    if (!isfinite(residual) || !isfinite(innovation_variance) ||
        innovation_variance <= 0.0f) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }
    normalized_innovation = residual * residual / innovation_variance;
    if (!isfinite(normalized_innovation) ||
        normalized_innovation >
            ekf->config.maximum_compass_yaw_innovation_squared) {
        if (ekf->rejected_compass_yaw_updates < UINT32_MAX) {
            ekf->rejected_compass_yaw_updates++;
        }
        ekf->health = VP_EKF_HEALTH_DEGRADED;
        return VP_RESULT_DATA_INVALID;
    }

    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        float projected = 0.0f;
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            projected += ekf->covariance[row][col] * h[col];
        }
        gain[row] = projected / innovation_variance;
        correction[row] = gain[row] * residual;
    }
    candidate_nominal = ekf->nominal;
    if (inject_position_error(&candidate_nominal, correction,
                              ekf->config.minimum_quaternion_norm) !=
            VP_RESULT_OK ||
        !nominal_within_bounds(&ekf->config, &candidate_nominal)) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }

    candidate_covariance = ekf->measurement_covariance;
    transform = ekf->transition;
    updated = ekf->propagated;
    memset(transform, 0, sizeof(ekf->transition));
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            transform[row][col] = (row == col ? 1.0f : 0.0f) - gain[row] * h[col];
        }
    }
    memset(updated, 0, sizeof(ekf->propagated));
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            for (k = 0U; k < VP_EKF_ERROR_STATE_SIZE; k++) {
                updated[row][col] += transform[row][k] *
                                     ekf->covariance[k][col];
            }
        }
    }
    for (row = 0U; row < VP_EKF_ERROR_STATE_SIZE; row++) {
        for (col = 0U; col < VP_EKF_ERROR_STATE_SIZE; col++) {
            float joseph = gain[row] * variance_rad2 * gain[col];
            for (k = 0U; k < VP_EKF_ERROR_STATE_SIZE; k++) {
                joseph += updated[row][k] * transform[col][k];
            }
            candidate_covariance[row][col] = joseph;
        }
    }
    if (!covariance_valid_and_symmetrize(&ekf->config, candidate_covariance,
                                          ekf->covariance_factor)) {
        ekf->health = VP_EKF_HEALTH_FAULT;
        return VP_RESULT_DATA_INVALID;
    }
    ekf->nominal = candidate_nominal;
    memcpy(ekf->covariance, candidate_covariance, sizeof(ekf->covariance));
    ekf->health = VP_EKF_HEALTH_HEALTHY;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_get_output(const vp_ekf_t *ekf,
                              vp_ekf_output_t *out_output)
{
    uint32_t i;
    if (ekf == 0 || out_output == 0 || !ekf->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!nominal_within_bounds(&ekf->config, &ekf->nominal)) {
        return VP_RESULT_DATA_INVALID;
    }
    out_output->nominal = ekf->nominal;
    out_output->sample_time_us = ekf->last_imu_time_us;
    out_output->health = ekf->health;
    out_output->rejected_imu_samples = ekf->rejected_imu_samples;
    out_output->rejected_gnss_position_updates =
        ekf->rejected_gnss_position_updates;
    out_output->rejected_gnss_velocity_updates =
        ekf->rejected_gnss_velocity_updates;
    out_output->rejected_baro_altitude_updates =
        ekf->rejected_baro_altitude_updates;
    out_output->rejected_stationary_velocity_updates =
        ekf->rejected_stationary_velocity_updates;
    out_output->rejected_compass_yaw_updates =
        ekf->rejected_compass_yaw_updates;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        const float variance = ekf->covariance[i][i];
        if (!vp_math_f32_is_finite(variance) || variance < 0.0f) {
            return VP_RESULT_DATA_INVALID;
        }
        out_output->marginal_stddev[i] = sqrtf(variance);
    }
    return ekf->health == VP_EKF_HEALTH_FAULT ? VP_RESULT_DATA_INVALID
                                               : VP_RESULT_OK;
}
