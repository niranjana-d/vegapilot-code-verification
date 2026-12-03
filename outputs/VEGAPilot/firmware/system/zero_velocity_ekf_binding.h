#ifndef VEGAPILOT_SYSTEM_ZERO_VELOCITY_EKF_BINDING_H
#define VEGAPILOT_SYSTEM_ZERO_VELOCITY_EKF_BINDING_H

#include "../estimation/state_estimator/ekf.h"
#include "../estimation/state_estimator/ekf_history.h"
#include "../health/sensor_health.h"

typedef struct {
    float velocity_variance_m2_s2;
    float gravity_m_s2;
    float maximum_gyro_rate_rad_s;
    float maximum_specific_force_error_m_s2;
    vp_time_us_t maximum_health_age_us;
} vp_zero_velocity_ekf_binding_config_t;

typedef struct {
    vp_zero_velocity_ekf_binding_config_t config;
    /* Persistent delayed-replay workspace; allocate outside the flight stack. */
    vp_ekf_history_snapshot_t history_snapshot;
    vp_ekf_t candidate;
} vp_zero_velocity_ekf_binding_t;

typedef struct {
    bool applied;
} vp_zero_velocity_ekf_binding_output_t;

vp_result_t vp_zero_velocity_ekf_binding_init(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_zero_velocity_ekf_binding_config_t *config);

/*
 * Apply zero-velocity aiding only with an independently confirmed stationary
 * window and a healthy, fresh IMU snapshot matching the exact sample/IMU epoch.
 */
vp_result_t vp_zero_velocity_ekf_binding_apply(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_imu_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    bool stationary_confirmed,
    vp_ekf_t *ekf,
    vp_zero_velocity_ekf_binding_output_t *out_output);

/* Current-epoch variant that applies the update and journals it atomically. */
vp_result_t vp_zero_velocity_ekf_binding_apply_recorded(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_imu_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    bool stationary_confirmed,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_zero_velocity_ekf_binding_output_t *out_output);

/* Apply confirmed stationary aiding at a retained historical IMU epoch.
 * The supplied sample must exactly match the sample recorded in history.
 */
vp_result_t vp_zero_velocity_ekf_binding_apply_delayed(
    vp_zero_velocity_ekf_binding_t *binding,
    const vp_imu_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    bool stationary_confirmed,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_zero_velocity_ekf_binding_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_ZERO_VELOCITY_EKF_BINDING_H */
