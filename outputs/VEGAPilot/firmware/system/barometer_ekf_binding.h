#ifndef VEGAPILOT_SYSTEM_BAROMETER_EKF_BINDING_H
#define VEGAPILOT_SYSTEM_BAROMETER_EKF_BINDING_H

#include "../estimation/state_estimator/ekf.h"
#include "../estimation/state_estimator/ekf_history.h"
#include "../health/sensor_health.h"
#include "../navigation/navigation.h"

typedef struct {
    float variance_down_m2;
    vp_time_us_t maximum_health_age_us;
    float maximum_absolute_altitude_m;
} vp_barometer_ekf_binding_config_t;

typedef struct {
    vp_barometer_ekf_binding_config_t config;
    /* Scratch for journaled current-epoch fusion; allocate outside task stack. */
    vp_ekf_t candidate;
} vp_barometer_ekf_binding_t;

typedef struct {
    float down_position_m;
    bool applied;
} vp_barometer_ekf_binding_output_t;

vp_result_t vp_barometer_ekf_binding_init(
    vp_barometer_ekf_binding_t *binding,
    const vp_barometer_ekf_binding_config_t *config);

/* Fuses one healthy, fresh, timestamp-matched barometer altitude sample.
 * Altitude datum must match home (or be explicitly home-relative); the EKF
 * sample epoch must match the latest IMU state exactly.
 */
vp_result_t vp_barometer_ekf_binding_apply(
    vp_barometer_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_barometer_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_t *ekf,
    vp_barometer_ekf_binding_output_t *out_output);

/* Current-epoch variant that commits the aiding update and journal together. */
vp_result_t vp_barometer_ekf_binding_apply_recorded(
    vp_barometer_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_barometer_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_barometer_ekf_binding_output_t *out_output);

/* Apply a health-qualified historical altitude sample through exact-epoch
 * checkpoint replay. Scratch and staging storage must be separate and static.
 */
vp_result_t vp_barometer_ekf_binding_apply_delayed(
    vp_barometer_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_barometer_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_t *scratch_ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_barometer_ekf_binding_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_BAROMETER_EKF_BINDING_H */
