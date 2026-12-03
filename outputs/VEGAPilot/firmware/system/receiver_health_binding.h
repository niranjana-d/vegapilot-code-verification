#ifndef VEGAPILOT_SYSTEM_RECEIVER_HEALTH_BINDING_H
#define VEGAPILOT_SYSTEM_RECEIVER_HEALTH_BINDING_H

#include "../failsafe/failsafe.h"
#include "../health/receiver_health.h"

/* Apply one receiver snapshot consistently to arming/mode and failsafe inputs. */
vp_result_t vp_receiver_health_bind_snapshot(
    const vp_receiver_health_snapshot_t *snapshot,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input);

/* Build status and evaluate policy atomically from one receiver snapshot. */
vp_result_t vp_receiver_health_evaluate_policy(
    const vp_receiver_health_snapshot_t *snapshot,
    const vp_flight_modes_t *modes,
    const vp_flight_readiness_t *base_readiness,
    const vp_failsafe_input_t *base_failsafe_input,
    vp_failsafe_t *failsafe,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input,
    vp_failsafe_decision_t *out_decision);

#endif /* VEGAPILOT_SYSTEM_RECEIVER_HEALTH_BINDING_H */
