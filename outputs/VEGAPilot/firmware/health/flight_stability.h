#ifndef VEGAPILOT_FLIGHT_STABILITY_H
#define VEGAPILOT_FLIGHT_STABILITY_H

#include "../estimation/state_estimator/ekf.h"
#include "../failsafe/failsafe.h"

typedef struct {
    uint64_t maximum_sample_age_us;
    float maximum_tilt_rad;
    float maximum_angular_rate_rad_s;
    float minimum_quaternion_norm;
    uint64_t exceed_duration_us;
    uint64_t recovery_duration_us;
} vp_flight_stability_config_t;

typedef struct {
    vp_flight_stability_config_t config;
    bool initialized;
    bool unstable;
    bool has_last_update;
    uint64_t last_update_us;
    uint64_t last_sample_time_us;
    bool exceed_timer_active;
    uint64_t exceed_since_us;
    bool recovery_timer_active;
    uint64_t recovery_since_us;
} vp_flight_stability_monitor_t;

typedef struct {
    bool measurement_valid;
    bool unstable;
    float roll_rad;
    float pitch_rad;
    float angular_rate_norm_rad_s;
} vp_flight_stability_output_t;

vp_result_t vp_flight_stability_initialize(
    const vp_flight_stability_config_t *config,
    vp_flight_stability_monitor_t *out_monitor);

/* Evaluate one fresh EKF/IMU pair with caller-configured limits and hysteresis. */
vp_result_t vp_flight_stability_update(
    vp_flight_stability_monitor_t *monitor,
    const vp_ekf_output_t *estimator,
    const vp_imu_sample_t *imu_sample,
    uint64_t now_us,
    vp_flight_stability_output_t *out_output);

/* A confirmed unstable state raises the existing critical-control input.
 * Stable/unknown data never clears an already asserted failsafe input.
 */
vp_result_t vp_flight_stability_apply_failsafe(
    const vp_flight_stability_output_t *stability,
    vp_failsafe_input_t *in_out_failsafe_input);

#endif /* VEGAPILOT_FLIGHT_STABILITY_H */
