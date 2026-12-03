#ifndef VEGAPILOT_STATE_ESTIMATOR_IMU_STATIONARITY_CANDIDATE_H
#define VEGAPILOT_STATE_ESTIMATOR_IMU_STATIONARITY_CANDIDATE_H

#include "../../../interfaces/sensors.h"

#define VP_IMU_STATIONARITY_MAX_WINDOW_SAMPLES 512U

typedef struct {
    uint32_t minimum_samples;
    vp_time_us_t maximum_window_us;
    vp_time_us_t maximum_sample_interval_us;
    float gravity_m_s2;
    float maximum_gyro_rate_rad_s;
    float maximum_specific_force_error_m_s2;
    float maximum_gyro_variance;
    float maximum_specific_force_axis_variance;
} vp_imu_stationarity_candidate_config_t;

typedef struct {
    vp_imu_stationarity_candidate_config_t config;
    vp_time_us_t first_sample_time_us;
    vp_time_us_t last_sample_time_us;
    uint32_t sample_count;
    vp_vec3f_t mean_gyro;
    vp_vec3f_t gyro_m2;
    vp_vec3f_t mean_specific_force;
    vp_vec3f_t specific_force_m2;
    bool initialized;
    bool candidate;
} vp_imu_stationarity_candidate_t;

vp_result_t vp_imu_stationarity_candidate_init(
    vp_imu_stationarity_candidate_t *detector,
    const vp_imu_stationarity_candidate_config_t *config);

/*
 * This is an inertial stationarity candidate only, not proof of zero velocity.
 * Callers must combine it with independent motion evidence before ZUPT.
 */
vp_result_t vp_imu_stationarity_candidate_observe(
    vp_imu_stationarity_candidate_t *detector,
    const vp_imu_sample_t *sample,
    bool *out_candidate);

void vp_imu_stationarity_candidate_reset(
    vp_imu_stationarity_candidate_t *detector);

#endif /* VEGAPILOT_STATE_ESTIMATOR_IMU_STATIONARITY_CANDIDATE_H */
