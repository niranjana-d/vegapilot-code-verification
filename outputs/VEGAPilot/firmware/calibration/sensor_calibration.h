#ifndef VEGAPILOT_CALIBRATION_SENSOR_CALIBRATION_H
#define VEGAPILOT_CALIBRATION_SENSOR_CALIBRATION_H

#include "../common/types.h"

#define VP_SENSOR_CALIBRATION_FORMAT_VERSION 1U
#define VP_SENSOR_CALIBRATION_RECORD_SIZE 64U

typedef enum {
    VP_SENSOR_CALIBRATION_ACCELEROMETER = 1,
    VP_SENSOR_CALIBRATION_GYROSCOPE = 2,
    VP_SENSOR_CALIBRATION_MAGNETOMETER = 3
} vp_sensor_calibration_kind_t;

/* A profile is supplied by the application/configuration store. Bias units
 * match raw input units; the matrix applies dimensionless scale/alignment. */
typedef struct {
    uint16_t format_version;
    vp_sensor_calibration_kind_t kind;
    uint32_t sensor_instance_id;
    bool calibrated;
    vp_vec3f_t bias;
    float correction_matrix[3][3];
} vp_sensor_calibration_profile_t;

/* All limits are caller-selected for the sensor and its units. */
typedef struct {
    vp_sensor_calibration_kind_t expected_kind;
    uint32_t expected_sensor_instance_id;
    float maximum_absolute_bias;
    float maximum_absolute_matrix_coefficient;
    float minimum_matrix_determinant;
    float maximum_matrix_determinant;
} vp_sensor_calibration_validation_t;

vp_result_t vp_sensor_calibration_validate(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile);

/* Apply corrected = matrix * (raw - bias); output is unchanged on failure. */
vp_result_t vp_sensor_calibration_apply(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile,
    vp_vec3f_t raw,
    vp_vec3f_t *out_corrected);

/* Fixed 64-byte little-endian record with a CRC-32. No storage backend or
 * calibration procedure is assumed; callers own acquisition and persistence. */
vp_result_t vp_sensor_calibration_encode(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile,
    uint8_t *out_record,
    uint16_t out_capacity,
    uint16_t *out_length);

vp_result_t vp_sensor_calibration_decode(
    const vp_sensor_calibration_validation_t *validation,
    const uint8_t *record,
    uint16_t record_length,
    vp_sensor_calibration_profile_t *out_profile);

#endif /* VEGAPILOT_CALIBRATION_SENSOR_CALIBRATION_H */
