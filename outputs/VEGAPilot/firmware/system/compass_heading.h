#ifndef VEGAPILOT_SYSTEM_COMPASS_HEADING_H
#define VEGAPILOT_SYSTEM_COMPASS_HEADING_H

#include "../estimation/state_estimator/ekf.h"
#include "../calibration/sensor_calibration.h"

typedef struct {
    vp_vec3f_t hard_iron_offset_u_t;
    /* Row-major 3x3 correction matrix applied after hard-iron subtraction. */
    float soft_iron_matrix[3][3];
    /* East-positive magnetic declination in radians. */
    float declination_rad;
    float minimum_horizontal_field_u_t;
    float maximum_field_magnitude_u_t;
} vp_compass_heading_config_t;

/* Derive a true-north-referenced NED yaw from a calibrated body-FRD field. */
vp_result_t vp_compass_heading_init(
    const vp_compass_heading_config_t *config);

/* Build heading configuration from a validated magnetometer profile. */
vp_result_t vp_compass_heading_config_from_profile(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile,
    float declination_rad,
    float minimum_horizontal_field_u_t,
    float maximum_field_magnitude_u_t,
    vp_compass_heading_config_t *out_config);

vp_result_t vp_compass_heading_compute(
    const vp_compass_heading_config_t *config,
    const vp_compass_sample_t *sample,
    const vp_ekf_t *ekf,
    float *out_yaw_rad);

/* Derive heading using an exact retained epoch's body-to-NED attitude. */
vp_result_t vp_compass_heading_compute_with_attitude(
    const vp_compass_heading_config_t *config,
    const vp_compass_sample_t *sample,
    vp_time_us_t attitude_time_us,
    const vp_quatf_t *attitude_body_to_ned,
    float *out_yaw_rad);

#endif /* VEGAPILOT_SYSTEM_COMPASS_HEADING_H */
