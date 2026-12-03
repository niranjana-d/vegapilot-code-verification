#ifndef VEGAPILOT_STATE_ESTIMATOR_EKF_H
#define VEGAPILOT_STATE_ESTIMATOR_EKF_H

#include "../../../common/types.h"
#include "../../../interfaces/sensors.h"

#define VP_EKF_ERROR_STATE_SIZE 15U

typedef enum {
    VP_EKF_HEALTH_UNINITIALIZED = 0,
    VP_EKF_HEALTH_HEALTHY,
    VP_EKF_HEALTH_DEGRADED,
    VP_EKF_HEALTH_FAULT
} vp_ekf_health_t;

typedef struct {
    vp_vec3f_t position_ned_m;
    vp_vec3f_t velocity_ned_m_s;
    /* Scalar-first rotation mapping vectors from body FRD into local NED. */
    vp_quatf_t attitude_body_to_ned;
    vp_vec3f_t gyro_bias_body_rad_s;
    vp_vec3f_t accel_bias_body_m_s2;
} vp_ekf_nominal_state_t;

typedef struct {
    float gravity_m_s2;
    uint64_t maximum_imu_dt_us;
    float gyro_noise_variance;
    float accel_noise_variance;
    float gyro_bias_walk_variance;
    float accel_bias_walk_variance;
    float minimum_quaternion_norm;
    float maximum_covariance_asymmetry;
    /* Caller-selected raw IMU vector magnitude limits; no sensor range implied. */
    float maximum_imu_angular_rate_rad_s;
    float maximum_imu_specific_force_m_s2;
    /* Per-axis normalized innovation squared limit for aligned GNSS updates. */
    float maximum_gnss_position_innovation_squared;
    float maximum_gnss_velocity_innovation_squared;
    float maximum_baro_altitude_innovation_squared;
    float maximum_stationary_velocity_innovation_squared;
    /* Scalar normalized innovation-squared gate for compass heading. */
    float maximum_compass_yaw_innovation_squared;
    /* Caller-selected Euclidean bounds; no flight limits are implied. */
    float maximum_position_norm_m;
    float maximum_velocity_norm_m_s;
    float maximum_gyro_bias_norm_rad_s;
    float maximum_accel_bias_norm_m_s2;
    /* Per-error-state diagonal caps; units follow the corresponding state. */
    float maximum_covariance_diagonal[VP_EKF_ERROR_STATE_SIZE];
} vp_ekf_config_t;

/* Fixed-size estimator context; application consumers should use output only. */
typedef struct {
    vp_ekf_config_t config;
    vp_ekf_nominal_state_t nominal;
    float covariance[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    /* Fixed workspaces keep large temporaries off the real-time task stack. */
    float transition[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    float intermediate[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    float propagated[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    float measurement_covariance[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    float covariance_factor[VP_EKF_ERROR_STATE_SIZE][VP_EKF_ERROR_STATE_SIZE];
    vp_time_us_t last_imu_time_us;
    vp_imu_sample_t last_accepted_imu_sample;
    bool has_last_accepted_imu_sample;
    uint32_t rejected_imu_samples;
    uint32_t rejected_gnss_position_updates;
    uint32_t rejected_gnss_velocity_updates;
    uint32_t rejected_baro_altitude_updates;
    uint32_t rejected_stationary_velocity_updates;
    uint32_t rejected_compass_yaw_updates;
    vp_ekf_health_t health;
    bool initialized;
} vp_ekf_t;

typedef struct {
    vp_ekf_nominal_state_t nominal;
    vp_time_us_t sample_time_us;
    vp_ekf_health_t health;
    uint32_t rejected_imu_samples;
    uint32_t rejected_gnss_position_updates;
    uint32_t rejected_gnss_velocity_updates;
    uint32_t rejected_baro_altitude_updates;
    uint32_t rejected_stationary_velocity_updates;
    uint32_t rejected_compass_yaw_updates;
    /* Marginal standard deviations in the 15-state error-state ordering. */
    float marginal_stddev[VP_EKF_ERROR_STATE_SIZE];
} vp_ekf_output_t;

/* Caller supplies initial nominal state and covariance diagonal explicitly. */
vp_result_t vp_ekf_initialize(
    const vp_ekf_config_t *config,
    const vp_ekf_nominal_state_t *initial_nominal,
    const float initial_covariance_diagonal[VP_EKF_ERROR_STATE_SIZE],
    vp_time_us_t initial_time_us,
    vp_ekf_t *out_ekf);

/*
 * Timestamp-checked IMU nominal/covariance prediction. IMU acceleration is
 * specific force in FRD. Aligned NED position and velocity updates follow.
 */
vp_result_t vp_ekf_predict_imu(vp_ekf_t *ekf,
                               const vp_imu_sample_t *imu_sample);

/*
 * Phase 38 NED position observation update. The observation must already be
 * converted to the estimator's local NED origin/datum and aligned to the
 * current IMU state epoch; delayed observations require history/repropagation
 * and are rejected. Each axis has an independent variance and innovation gate.
 */
vp_result_t vp_ekf_update_position_ned(
    vp_ekf_t *ekf,
    vp_time_us_t measurement_time_us,
    vp_vec3f_t position_ned_m,
    vp_vec3f_t variance_ned_m2);

/* Timestamp-aligned NED velocity observation with independent axis variance. */
vp_result_t vp_ekf_update_velocity_ned(
    vp_ekf_t *ekf,
    vp_time_us_t measurement_time_us,
    vp_vec3f_t velocity_ned_m_s,
    vp_vec3f_t variance_ned_m2_s2);

/*
 * Zero-velocity aiding for stationary periods confirmed by an independent
 * caller policy. It uses a separate innovation gate and rejection counter.
 */
vp_result_t vp_ekf_update_zero_velocity_ned(
    vp_ekf_t *ekf,
    vp_time_us_t measurement_time_us,
    float variance_m2_s2,
    bool stationary_confirmed);

/* Scalar positive-down vertical position observation at the current IMU epoch. */
vp_result_t vp_ekf_update_down_position_ned(
    vp_ekf_t *ekf,
    vp_time_us_t measurement_time_us,
    float down_position_m,
    float variance_down_m2);

/*
 * Current-epoch update from a calibrated, tilt-compensated local-NED heading.
 * Heading is radians clockwise from north; declination and calibration are
 * supplied by the caller. Delayed compass observations are rejected.
 */
vp_result_t vp_ekf_update_compass_yaw_ned(
    vp_ekf_t *ekf,
    vp_time_us_t measurement_time_us,
    float yaw_rad,
    float variance_rad2);

vp_result_t vp_ekf_get_output(const vp_ekf_t *ekf,
                              vp_ekf_output_t *out_output);

#endif /* VEGAPILOT_STATE_ESTIMATOR_EKF_H */
