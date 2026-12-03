#ifndef VEGAPILOT_SYSTEM_FAILSAFE_ACTION_BINDING_H
#define VEGAPILOT_SYSTEM_FAILSAFE_ACTION_BINDING_H

#include "../failsafe/failsafe.h"
#include "../mission/mission.h"
#include "altitude_mode_runtime.h"

typedef struct {
    bool mission_abort_required;
    bool arm_inhibit_required;
    bool actuator_disarm_required;
    bool block_mode_commands;
    bool mode_transition_applied;
    vp_flight_mode_transition_t transition;
} vp_failsafe_action_event_t;

/* Apply a failsafe mode request through the ALT_HOLD lifecycle adapter. */
vp_result_t vp_failsafe_apply_altitude_mode_decision(
    const vp_failsafe_decision_t *decision,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_failsafe_action_event_t *out_event);

/* Fulfill a mission-abort event against the transactional mission manager. */
vp_result_t vp_failsafe_apply_mission_abort_event(
    const vp_failsafe_action_event_t *event,
    vp_mission_t *mission,
    bool navigation_valid,
    bool rtl_guidance_ready,
    bool land_guidance_ready,
    bool *out_abort_applied,
    vp_mission_update_result_t *out_result);

/* Apply an external mode command only when the current failsafe event allows it. */
vp_result_t vp_failsafe_apply_external_mode_command(
    const vp_failsafe_action_event_t *event,
    vp_altitude_mode_runtime_t *runtime,
    vp_flight_mode_t requested_mode,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_flight_mode_transition_t *out_transition);

/* Apply an external arm command only when the current failsafe event allows it. */
vp_result_t vp_failsafe_apply_external_arm_command(
    const vp_failsafe_action_event_t *event,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    uint32_t *out_failure_reasons);

#endif /* VEGAPILOT_SYSTEM_FAILSAFE_ACTION_BINDING_H */
