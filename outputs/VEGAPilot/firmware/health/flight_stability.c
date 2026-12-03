#include "flight_stability.h"

#include <math.h>
#include <string.h>

#include "../math/math_utils.h"

static bool valid_config(const vp_flight_stability_config_t *config)
{
    return config != NULL && config->maximum_sample_age_us > 0U &&
           vp_math_f32_is_finite(config->maximum_tilt_rad) &&
           config->maximum_tilt_rad > 0.0f &&
           config->maximum_tilt_rad < VP_MATH_PI_F &&
           vp_math_f32_is_finite(config->maximum_angular_rate_rad_s) &&
           config->maximum_angular_rate_rad_s > 0.0f &&
           vp_math_f32_is_finite(config->minimum_quaternion_norm) &&
           config->minimum_quaternion_norm > 0.0f &&
           config->exceed_duration_us > 0U &&
           config->recovery_duration_us > 0U;
}

vp_result_t vp_flight_stability_initialize(
    const vp_flight_stability_config_t *config,
    vp_flight_stability_monitor_t *out_monitor)
{
    if (config == NULL || out_monitor == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!valid_config(config)) {
        return VP_RESULT_DATA_INVALID;
    }
    memset(out_monitor, 0, sizeof(*out_monitor));
    out_monitor->config = *config;
    out_monitor->initialized = true;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_stability_update(
    vp_flight_stability_monitor_t *monitor,
    const vp_ekf_output_t *estimator,
    const vp_imu_sample_t *imu_sample,
    uint64_t now_us,
    vp_flight_stability_output_t *out_output)
{
    vp_flight_stability_output_t output = {0};
    vp_quatf_t q;
    float sin_pitch;
    float rate_squared;
    bool exceeds_limit;

    if (monitor == NULL || estimator == NULL || imu_sample == NULL ||
        out_output == NULL || !monitor->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    output.unstable = monitor->unstable;
    *out_output = output;
    if (!valid_config(&monitor->config)) {
        return VP_RESULT_DATA_INVALID;
    }
    if ((int32_t)estimator->health < (int32_t)VP_EKF_HEALTH_UNINITIALIZED ||
        estimator->health > VP_EKF_HEALTH_FAULT ||
        estimator->health != VP_EKF_HEALTH_HEALTHY ||
        !imu_sample->header.timestamp_valid ||
        (imu_sample->valid_fields & VP_IMU_HAS_GYRO) == 0U ||
        estimator->sample_time_us != imu_sample->header.sample_time_us ||
        now_us < estimator->sample_time_us ||
        now_us - estimator->sample_time_us >
            monitor->config.maximum_sample_age_us ||
        !vp_math_f32_is_finite(imu_sample->angular_rate_body_frd_rad_s.x) ||
        !vp_math_f32_is_finite(imu_sample->angular_rate_body_frd_rad_s.y) ||
        !vp_math_f32_is_finite(imu_sample->angular_rate_body_frd_rad_s.z) ||
        !vp_math_f32_is_finite(estimator->nominal.attitude_body_to_ned.w) ||
        !vp_math_f32_is_finite(estimator->nominal.attitude_body_to_ned.x) ||
        !vp_math_f32_is_finite(estimator->nominal.attitude_body_to_ned.y) ||
        !vp_math_f32_is_finite(estimator->nominal.attitude_body_to_ned.z)) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (monitor->has_last_update && now_us < monitor->last_update_us) {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (monitor->has_last_update &&
        imu_sample->header.sample_time_us <= monitor->last_sample_time_us) {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (vp_quatf_normalize(estimator->nominal.attitude_body_to_ned,
                           monitor->config.minimum_quaternion_norm, &q) !=
        VP_RESULT_OK) {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }

    output.roll_rad = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                             1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    sin_pitch = 2.0f * (q.w * q.y - q.z * q.x);
    if (sin_pitch > 1.0f) sin_pitch = 1.0f;
    if (sin_pitch < -1.0f) sin_pitch = -1.0f;
    output.pitch_rad = asinf(sin_pitch);
    rate_squared =
        imu_sample->angular_rate_body_frd_rad_s.x *
            imu_sample->angular_rate_body_frd_rad_s.x +
        imu_sample->angular_rate_body_frd_rad_s.y *
            imu_sample->angular_rate_body_frd_rad_s.y +
        imu_sample->angular_rate_body_frd_rad_s.z *
            imu_sample->angular_rate_body_frd_rad_s.z;
    output.angular_rate_norm_rad_s = sqrtf(rate_squared);
    if (!vp_math_f32_is_finite(output.roll_rad) ||
        !vp_math_f32_is_finite(output.pitch_rad) ||
        !vp_math_f32_is_finite(output.angular_rate_norm_rad_s)) {
        *out_output = (vp_flight_stability_output_t){0};
        out_output->unstable = monitor->unstable;
        return VP_RESULT_DATA_INVALID;
    }

    exceeds_limit = fabsf(output.roll_rad) > monitor->config.maximum_tilt_rad ||
                    fabsf(output.pitch_rad) > monitor->config.maximum_tilt_rad ||
                    output.angular_rate_norm_rad_s >
                        monitor->config.maximum_angular_rate_rad_s;
    if (exceeds_limit) {
        monitor->recovery_timer_active = false;
        if (!monitor->exceed_timer_active) {
            monitor->exceed_timer_active = true;
            monitor->exceed_since_us = now_us;
        }
        if (now_us - monitor->exceed_since_us >=
            monitor->config.exceed_duration_us) {
            monitor->unstable = true;
        }
    } else {
        monitor->exceed_timer_active = false;
        if (monitor->unstable) {
            if (!monitor->recovery_timer_active) {
                monitor->recovery_timer_active = true;
                monitor->recovery_since_us = now_us;
            }
            if (now_us - monitor->recovery_since_us >=
                monitor->config.recovery_duration_us) {
                monitor->unstable = false;
                monitor->recovery_timer_active = false;
            }
        } else {
            monitor->recovery_timer_active = false;
        }
    }
    monitor->last_update_us = now_us;
    monitor->last_sample_time_us = imu_sample->header.sample_time_us;
    monitor->has_last_update = true;
    output.measurement_valid = true;
    output.unstable = monitor->unstable;
    *out_output = output;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_stability_apply_failsafe(
    const vp_flight_stability_output_t *stability,
    vp_failsafe_input_t *in_out_failsafe_input)
{
    if (stability == NULL || in_out_failsafe_input == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!stability->measurement_valid) {
        return VP_RESULT_NOT_READY;
    }
    if (stability->unstable) {
        in_out_failsafe_input->critical_control_failure = true;
    }
    return VP_RESULT_OK;
}
