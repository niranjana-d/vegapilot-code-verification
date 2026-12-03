#ifndef VEGAPILOT_SYSTEM_ESTIMATOR_HEALTH_BINDING_H
#define VEGAPILOT_SYSTEM_ESTIMATOR_HEALTH_BINDING_H

#include "../estimation/state_estimator/ekf.h"
#include "../failsafe/failsafe.h"

typedef struct {
    uint64_t maximum_state_age_us;
    float maximum_position_stddev_m;
    float maximum_velocity_stddev_m_s;
    float maximum_attitude_stddev_rad;
    float minimum_quaternion_norm;
} vp_estimator_health_binding_config_t;

/* Map timestamped EKF output and configured uncertainty bounds to policy. */
vp_result_t vp_estimator_health_bind_output(
    const vp_estimator_health_binding_config_t *config,
    const vp_ekf_output_t *estimator_output,
    uint64_t now_us,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input);

#endif /* VEGAPILOT_SYSTEM_ESTIMATOR_HEALTH_BINDING_H */
