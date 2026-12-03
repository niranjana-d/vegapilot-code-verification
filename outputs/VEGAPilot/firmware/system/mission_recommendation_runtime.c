#include "mission_recommendation_runtime.h"

#include <stddef.h>
#include <string.h>

vp_result_t vp_mission_recommendation_runtime_initialize(
    vp_mission_recommendation_runtime_t *runtime)
{
    if (runtime == NULL) return VP_RESULT_INVALID_ARGUMENT;
    memset(runtime, 0, sizeof(*runtime));
    return VP_RESULT_OK;
}

vp_result_t vp_mission_recommendation_runtime_submit(
    vp_mission_recommendation_runtime_t *runtime,
    const vp_mission_update_result_t *mission_result)
{
    if (runtime == NULL || mission_result == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (mission_result->event != VP_MISSION_EVENT_MISSION_COMPLETE &&
        mission_result->event != VP_MISSION_EVENT_MISSION_ABORTED)
        return VP_RESULT_NOT_READY;
    /* A newer terminal event supersedes any older retained recommendation. */
    memset(&runtime->result, 0, sizeof(runtime->result));
    runtime->pending = false;
    switch (mission_result->recommendation) {
    case VP_MISSION_ACTION_REQUEST_RTL:
    case VP_MISSION_ACTION_REQUEST_LAND:
        runtime->result = *mission_result;
        runtime->pending = true;
        return VP_RESULT_OK;
    case VP_MISSION_ACTION_NONE:
        return VP_RESULT_NOT_READY;
    case VP_MISSION_ACTION_NO_SAFE_GUIDANCE:
        return VP_RESULT_UNSUPPORTED;
    default:
        return VP_RESULT_DATA_INVALID;
    }
}

vp_result_t vp_mission_recommendation_runtime_step(
    vp_mission_recommendation_runtime_t *runtime,
    vp_altitude_mode_runtime_t *mode_runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_flight_mode_transition_t *out_transition)
{
    vp_result_t result;
    if (runtime == NULL || mode_runtime == NULL || readiness == NULL ||
        out_transition == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_transition, 0, sizeof(*out_transition));
    out_transition->previous_mode = mode_runtime->modes.flight_mode;
    out_transition->requested_mode = mode_runtime->modes.flight_mode;
    out_transition->current_mode = mode_runtime->modes.flight_mode;
    if (!runtime->pending) return VP_RESULT_NOT_READY;

    result = vp_mission_recommendation_binding_apply(
        &runtime->result, mode_runtime, readiness, current_altitude_m,
        out_transition);
    if (result != VP_RESULT_NOT_READY) {
        memset(&runtime->result, 0, sizeof(runtime->result));
        runtime->pending = false;
    }
    return result;
}

void vp_mission_recommendation_runtime_cancel(
    vp_mission_recommendation_runtime_t *runtime)
{
    if (runtime == NULL) return;
    memset(runtime, 0, sizeof(*runtime));
}
