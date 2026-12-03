#ifndef VEGAPILOT_STATE_ESTIMATOR_EKF_STATIONARY_INITIALIZER_H
#define VEGAPILOT_STATE_ESTIMATOR_EKF_STATIONARY_INITIALIZER_H

#include "ekf.h"

#define VP_EKF_INITIALIZER_MAX_WINDOW_SAMPLES 512U

typedef struct {
    uint32_t minimum_samples;
    vp_time_us_t maximum_window_us;
    vp_time_us_t maximum_sample_interval_us;
    float gravity_m_s2;
    float maximum_specific_force_error_m_s2;
    float maximum_gyro_rate_rad_s;
    float maximum_gyro_variance;
    float maximum_accel_variance;
    float minimum_quaternion_norm;
    float initial_yaw_rad;
    float minimum_yaw_variance_rad2;
    float initial_covariance_diagonal[VP_EKF_ERROR_STATE_SIZE];
} vp_ekf_stationary_initializer_config_t;

typedef struct {
    vp_ekf_stationary_initializer_config_t config;
    vp_time_us_t first_sample_time_us;
    vp_time_us_t last_sample_time_us;
    uint32_t sample_count;
    vp_vec3f_t mean_gyro;
    vp_vec3f_t mean_accel;
    vp_vec3f_t gyro_m2;
    vp_vec3f_t accel_m2;
    bool initialized;
    bool complete;
} vp_ekf_stationary_initializer_t;

typedef struct {
    vp_ekf_nominal_state_t initial_nominal;
    float initial_covariance_diagonal[VP_EKF_ERROR_STATE_SIZE];
    vp_time_us_t initial_time_us;
} vp_ekf_stationary_initializer_output_t;

vp_result_t vp_ekf_stationary_initializer_init(
    vp_ekf_stationary_initializer_t *initializer,
    const vp_ekf_stationary_initializer_config_t *config);

/* Add one sample only when an independent caller policy also confirms a safe
 * stationary window. Motion, invalid fields or broken timestamp continuity
 * discard the current window. A successful result emits an EKF seed once.
 */
vp_result_t vp_ekf_stationary_initializer_add_sample(
    vp_ekf_stationary_initializer_t *initializer,
    const vp_imu_sample_t *sample,
    bool stationary_confirmed,
    vp_ekf_stationary_initializer_output_t *out_output);

void vp_ekf_stationary_initializer_reset(
    vp_ekf_stationary_initializer_t *initializer);

#endif /* VEGAPILOT_STATE_ESTIMATOR_EKF_STATIONARY_INITIALIZER_H */
