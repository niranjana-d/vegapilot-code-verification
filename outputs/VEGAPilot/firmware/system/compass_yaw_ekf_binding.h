#ifndef VEGAPILOT_SYSTEM_COMPASS_YAW_EKF_BINDING_H
#define VEGAPILOT_SYSTEM_COMPASS_YAW_EKF_BINDING_H

#include "../estimation/state_estimator/ekf.h"
#include "../estimation/state_estimator/ekf_history.h"
#include "../health/sensor_health.h"
#include "compass_heading.h"

typedef struct {
    float yaw_variance_rad2;
    vp_time_us_t maximum_health_age_us;
    /* Caller-selected plausibility limit; not a sensor specification. */
    float maximum_field_magnitude_u_t;
} vp_compass_yaw_ekf_binding_config_t;

typedef struct {
    vp_compass_yaw_ekf_binding_config_t config;
    /* Persistent lookup workspace for delayed heading tilt compensation. */
    vp_ekf_history_snapshot_t history_snapshot;
    /* Persistent replay workspace; allocate the binding outside task stack. */
    vp_ekf_t candidate;
} vp_compass_yaw_ekf_binding_t;

typedef struct {
    float yaw_rad;
    bool applied;
} vp_compass_yaw_ekf_binding_output_t;

vp_result_t vp_compass_yaw_ekf_binding_init(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_yaw_ekf_binding_config_t *config);

/*
 * The heading must already be calibrated and tilt-compensated, in local NED,
 * radians clockwise from north. This binding validates sample/health identity
 * and freshness; it does not derive heading from raw magnetic-field data.
 */
vp_result_t vp_compass_yaw_ekf_binding_apply(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    float calibrated_tilt_compensated_yaw_rad,
    vp_ekf_t *ekf,
    vp_compass_yaw_ekf_binding_output_t *out_output);

/* Derive heading from the sample, then apply the same health/epoch checks and
 * EKF update in one call. Calibration remains explicit caller configuration.
 */
vp_result_t vp_compass_yaw_ekf_binding_apply_calibrated(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_heading_config_t *heading_config,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_t *ekf,
    vp_compass_yaw_ekf_binding_output_t *out_output);

/* Current-epoch calibrated-yaw variant that commits the update and journal. */
vp_result_t vp_compass_yaw_ekf_binding_apply_recorded(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    float calibrated_tilt_compensated_yaw_rad,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_compass_yaw_ekf_binding_output_t *out_output);

/* Derive current-epoch heading, then commit compass fusion and journal. */
vp_result_t vp_compass_yaw_ekf_binding_apply_calibrated_recorded(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_heading_config_t *heading_config,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_compass_yaw_ekf_binding_output_t *out_output);

/* Apply an already calibrated historical NED yaw through transactional replay. */
vp_result_t vp_compass_yaw_ekf_binding_apply_delayed(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    float calibrated_tilt_compensated_yaw_rad,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_compass_yaw_ekf_binding_output_t *out_output);

/* Derive heading with the matching historical attitude, then replay it. */
vp_result_t vp_compass_yaw_ekf_binding_apply_calibrated_delayed(
    vp_compass_yaw_ekf_binding_t *binding,
    const vp_compass_heading_config_t *heading_config,
    const vp_compass_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_compass_yaw_ekf_binding_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_COMPASS_YAW_EKF_BINDING_H */
