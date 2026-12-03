#include "ekf_attitude_telemetry_binding.h"

#include "../math/math_utils.h"

#include <math.h>

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

vp_result_t vp_ekf_attitude_telemetry_binding_map(
    const vp_ekf_output_t *estimator,
    const vp_imu_sample_t *imu_sample,
    const vp_flight_readiness_t *readiness,
    uint32_t time_boot_ms,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot)
{
    vp_quatf_t q;
    vp_mavlink_telemetry_snapshot_t candidate;
    float pitch_sine;
    float roll;
    float pitch;
    float yaw;

    if (estimator == 0 || imu_sample == 0 || readiness == 0 ||
        in_out_snapshot == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!readiness->estimator_valid || !readiness->attitude_valid ||
        estimator->health != VP_EKF_HEALTH_HEALTHY ||
        !imu_sample->header.timestamp_valid ||
        imu_sample->header.sample_time_us != estimator->sample_time_us ||
        (imu_sample->valid_fields & VP_IMU_HAS_GYRO) == 0U ||
        !finite_vec3(imu_sample->angular_rate_body_frd_rad_s) ||
        !finite_vec3(estimator->nominal.gyro_bias_body_rad_s)) {
        return VP_RESULT_NOT_READY;
    }
    if (vp_quatf_normalize(estimator->nominal.attitude_body_to_ned,
                           1.0e-6f, &q) != VP_RESULT_OK) {
        return VP_RESULT_DATA_INVALID;
    }

    roll = atan2f(2.0f * (q.w * q.x + q.y * q.z),
                  1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    pitch_sine = 2.0f * (q.w * q.y - q.z * q.x);
    if (pitch_sine > 1.0f) pitch_sine = 1.0f;
    if (pitch_sine < -1.0f) pitch_sine = -1.0f;
    pitch = asinf(pitch_sine);
    yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y),
                 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
    if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
        return VP_RESULT_DATA_INVALID;
    }

    candidate = *in_out_snapshot;
    candidate.attitude_valid = true;
    candidate.time_boot_ms = time_boot_ms;
    candidate.roll_rad = roll;
    candidate.pitch_rad = pitch;
    candidate.yaw_rad = yaw;
    candidate.rollspeed_rad_s = imu_sample->angular_rate_body_frd_rad_s.x -
                                estimator->nominal.gyro_bias_body_rad_s.x;
    candidate.pitchspeed_rad_s = imu_sample->angular_rate_body_frd_rad_s.y -
                                 estimator->nominal.gyro_bias_body_rad_s.y;
    candidate.yawspeed_rad_s = imu_sample->angular_rate_body_frd_rad_s.z -
                               estimator->nominal.gyro_bias_body_rad_s.z;
    if (!isfinite(candidate.rollspeed_rad_s) ||
        !isfinite(candidate.pitchspeed_rad_s) ||
        !isfinite(candidate.yawspeed_rad_s)) {
        return VP_RESULT_DATA_INVALID;
    }
    *in_out_snapshot = candidate;
    return VP_RESULT_OK;
}
