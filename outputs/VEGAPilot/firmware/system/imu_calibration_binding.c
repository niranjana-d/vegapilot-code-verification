#include "imu_calibration_binding.h"

#include <string.h>

static bool pair_is_valid(const vp_sensor_calibration_validation_t *validation,
                          const vp_sensor_calibration_profile_t *profile,
                          vp_sensor_calibration_kind_t kind)
{
    return validation != NULL && profile != NULL &&
           validation->expected_kind == kind && profile->kind == kind &&
           validation->expected_sensor_instance_id != 0U &&
           validation->expected_sensor_instance_id == profile->sensor_instance_id;
}

vp_result_t vp_imu_calibration_apply_sample(
    const vp_imu_sample_t *raw_sample,
    const vp_sensor_calibration_validation_t *accel_validation,
    const vp_sensor_calibration_profile_t *accel_profile,
    const vp_sensor_calibration_validation_t *gyro_validation,
    const vp_sensor_calibration_profile_t *gyro_profile,
    vp_imu_sample_t *out_sample)
{
    const uint32_t known_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    vp_imu_sample_t candidate;
    vp_result_t result;

    if (raw_sample == NULL || out_sample == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (!raw_sample->header.timestamp_valid ||
        (raw_sample->valid_fields & ~known_fields) != 0U ||
        raw_sample->valid_fields == 0U) return VP_RESULT_DATA_INVALID;

    candidate = *raw_sample;
    if ((raw_sample->valid_fields & VP_IMU_HAS_ACCEL) != 0U) {
        if (!pair_is_valid(accel_validation, accel_profile,
                           VP_SENSOR_CALIBRATION_ACCELEROMETER))
            return VP_RESULT_NOT_READY;
        result = vp_sensor_calibration_apply(accel_validation, accel_profile,
            raw_sample->acceleration_body_frd_m_s2,
            &candidate.acceleration_body_frd_m_s2);
        if (result != VP_RESULT_OK) return result;
    } else {
        memset(&candidate.acceleration_body_frd_m_s2, 0,
               sizeof(candidate.acceleration_body_frd_m_s2));
    }

    if ((raw_sample->valid_fields & VP_IMU_HAS_GYRO) != 0U) {
        if (!pair_is_valid(gyro_validation, gyro_profile,
                           VP_SENSOR_CALIBRATION_GYROSCOPE))
            return VP_RESULT_NOT_READY;
        result = vp_sensor_calibration_apply(gyro_validation, gyro_profile,
            raw_sample->angular_rate_body_frd_rad_s,
            &candidate.angular_rate_body_frd_rad_s);
        if (result != VP_RESULT_OK) return result;
    } else {
        memset(&candidate.angular_rate_body_frd_rad_s, 0,
               sizeof(candidate.angular_rate_body_frd_rad_s));
    }

    *out_sample = candidate;
    return VP_RESULT_OK;
}
