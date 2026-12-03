#include "failsafe_action_binding.h"

vp_result_t vp_failsafe_apply_altitude_mode_decision(
    const vp_failsafe_decision_t *decision,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    const float current_altitude_m,
    vp_failsafe_action_event_t *out_event)
{
    vp_failsafe_action_event_t event = {0};
    vp_result_t result = VP_RESULT_OK;

    if (decision == 0 || runtime == 0 || readiness == 0 || out_event == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    event.mission_abort_required = decision->mission_abort_required;
    event.arm_inhibit_required =
        decision->action == VP_FAILSAFE_ACTION_INHIBIT_ARM;
    event.actuator_disarm_required =
        decision->action == VP_FAILSAFE_ACTION_DISARM_LANDED ||
        decision->disarm_required;
    event.block_mode_commands = decision->block_mode_commands ||
        event.arm_inhibit_required || event.actuator_disarm_required ||
        decision->action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE;

    switch (decision->action) {
    case VP_FAILSAFE_ACTION_CONTINUE:
    case VP_FAILSAFE_ACTION_REPORT_WARNING:
    case VP_FAILSAFE_ACTION_INHIBIT_ARM:
    case VP_FAILSAFE_ACTION_DISARM_LANDED:
    case VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE:
        break;
    case VP_FAILSAFE_ACTION_REQUEST_MODE:
    case VP_FAILSAFE_ACTION_ABORT_MISSION_AND_REQUEST_MODE:
        if (decision->has_target_mode) {
            vp_altitude_mode_runtime_t candidate = *runtime;
            result = vp_altitude_mode_runtime_select(
                &candidate, decision->target_mode, readiness,
                current_altitude_m, &event.transition);
            if (result == VP_RESULT_OK) {
                *runtime = candidate;
                event.mode_transition_applied = event.transition.mode_changed;
            }
        } else if (decision->action == VP_FAILSAFE_ACTION_REQUEST_MODE) {
            result = VP_RESULT_DATA_INVALID;
        }
        break;
    default:
        return VP_RESULT_INVALID_ARGUMENT;
    }

    *out_event = event;
    return result;
}

vp_result_t vp_failsafe_apply_mission_abort_event(
    const vp_failsafe_action_event_t *event,
    vp_mission_t *mission,
    const bool navigation_valid,
    const bool rtl_guidance_ready,
    const bool land_guidance_ready,
    bool *out_abort_applied,
    vp_mission_update_result_t *out_result)
{
    vp_mission_t candidate;
    vp_mission_update_result_t result = {0};
    vp_result_t status;

    if (event == 0 || mission == 0 || out_abort_applied == 0 ||
        out_result == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!event->mission_abort_required) {
        *out_abort_applied = false;
        *out_result = result;
        return VP_RESULT_OK;
    }

    candidate = *mission;
    status = vp_mission_abort(&candidate, navigation_valid,
                              rtl_guidance_ready, land_guidance_ready,
                              &result);
    if (status != VP_RESULT_OK) return status;

    *mission = candidate;
    *out_abort_applied = true;
    *out_result = result;
    return VP_RESULT_OK;
}

vp_result_t vp_failsafe_apply_external_mode_command(
    const vp_failsafe_action_event_t *event,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_mode_t requested_mode,
    const vp_flight_readiness_t *readiness,
    const float current_altitude_m,
    vp_flight_mode_transition_t *out_transition)
{
    if (event == 0 || runtime == 0 || readiness == 0 || out_transition == 0)
        return VP_RESULT_INVALID_ARGUMENT;
    if (event->block_mode_commands || event->arm_inhibit_required ||
        event->actuator_disarm_required) {
        return VP_RESULT_NOT_READY;
    }
    return vp_altitude_mode_runtime_select(runtime, requested_mode,
                                           readiness, current_altitude_m,
                                           out_transition);
}

vp_result_t vp_failsafe_apply_external_arm_command(
    const vp_failsafe_action_event_t *event,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    const float current_altitude_m,
    uint32_t *out_failure_reasons)
{
    if (event == 0 || runtime == 0 || readiness == 0 ||
        out_failure_reasons == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (event->block_mode_commands || event->arm_inhibit_required ||
        event->actuator_disarm_required) {
        return VP_RESULT_NOT_READY;
    }
    return vp_altitude_mode_runtime_arm(runtime, readiness,
                                        current_altitude_m,
                                        out_failure_reasons);
}
