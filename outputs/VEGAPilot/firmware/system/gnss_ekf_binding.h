#ifndef VEGAPILOT_SYSTEM_GNSS_EKF_BINDING_H
#define VEGAPILOT_SYSTEM_GNSS_EKF_BINDING_H

#include "../estimation/state_estimator/ekf.h"
#include "../estimation/state_estimator/ekf_history.h"
#include "../health/sensor_health.h"
#include "../navigation/navigation.h"

typedef struct {
    vp_vec3f_t position_variance_ned_m2;
    vp_vec3f_t velocity_variance_ned_m2_s2;
    vp_time_us_t maximum_health_age_us;
    /* Caller-selected rejection limits for driver-reported accuracy in metres. */
    float maximum_horizontal_accuracy_m;
    float maximum_vertical_accuracy_m;
    /* Permit configured position variances when neither accuracy field exists. */
    bool allow_configured_accuracy_fallback;
} vp_gnss_ekf_binding_config_t;

/* Caller-owned fixed workspace keeps the EKF transaction off the task stack. */
typedef struct {
    vp_gnss_ekf_binding_config_t config;
    vp_ekf_t candidate;
} vp_gnss_ekf_binding_t;

typedef struct {
    vp_vec3f_t position_ned_m;
    bool position_applied;
    bool velocity_applied;
    bool accuracy_fallback_used;
} vp_gnss_ekf_binding_output_t;

vp_result_t vp_gnss_ekf_binding_init(
    vp_gnss_ekf_binding_t *binding,
    const vp_gnss_ekf_binding_config_t *config);

/* Requires a healthy/fresh health snapshot covering the fields in the sample,
 * When accuracy fields are present, both must be positive, finite and within
 * configured limits. If neither is present, configured fallback variance must
 * be enabled. A one-sided report is rejected. Also requires a timestamped 3-D
 * fix with compatible datum and exact current EKF epoch. Position and optional
 * velocity commit atomically.
 */
vp_result_t vp_gnss_ekf_binding_apply(
    vp_gnss_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_gnss_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_t *ekf,
    vp_gnss_ekf_binding_output_t *out_output);

/* Current-epoch variant that commits position, optional velocity, and journal
 * entry together. The caller supplies one fixed staging checkpoint.
 */
vp_result_t vp_gnss_ekf_binding_apply_recorded(
    vp_gnss_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_gnss_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entry,
    vp_gnss_ekf_binding_output_t *out_output);

/* Apply a health-qualified historical GNSS fix through the transactional
 * replay path. Position and optional velocity replay as one aiding event.
 */
vp_result_t vp_gnss_ekf_binding_apply_delayed(
    vp_gnss_ekf_binding_t *binding,
    const vp_navigation_t *navigation,
    const vp_gnss_sample_t *sample,
    const vp_sensor_health_snapshot_t *health,
    vp_ekf_history_t *history,
    vp_ekf_t *ekf,
    vp_ekf_history_entry_t *staging_entries,
    uint32_t staging_capacity,
    vp_gnss_ekf_binding_output_t *out_output);

#endif /* VEGAPILOT_SYSTEM_GNSS_EKF_BINDING_H */
