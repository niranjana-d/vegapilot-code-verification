#ifndef VEGAPILOT_SYSTEM_IMU_CALIBRATION_BINDING_H
#define VEGAPILOT_SYSTEM_IMU_CALIBRATION_BINDING_H

#include "../calibration/sensor_calibration.h"
#include "../interfaces/sensors.h"

/* Apply the matching accel/gyro profiles to one timestamped IMU sample.
 * Output is committed only after every present field is calibrated. */
vp_result_t vp_imu_calibration_apply_sample(
    const vp_imu_sample_t *raw_sample,
    const vp_sensor_calibration_validation_t *accelerometer_validation,
    const vp_sensor_calibration_profile_t *accelerometer_profile,
    const vp_sensor_calibration_validation_t *gyroscope_validation,
    const vp_sensor_calibration_profile_t *gyroscope_profile,
    vp_imu_sample_t *out_sample);

#endif
