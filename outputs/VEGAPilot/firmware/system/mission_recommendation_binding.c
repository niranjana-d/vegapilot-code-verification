#include "mission_recommendation_binding.h"

#include <stddef.h>
#include <string.h>

vp_result_t vp_mission_recommendation_binding_apply(
    const vp_mission_update_result_t *mission_result,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_flight_mode_transition_t *out_transition)
{
    vp_flight_mode_t requested_mode;

    if (mission_result == NULL || runtime == NULL || readiness == NULL ||
        out_transition == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_transition, 0, sizeof(*out_transition));
    out_transition->previous_mode = runtime->modes.flight_mode;
    out_transition->requested_mode = runtime->modes.flight_mode;
    out_transition->current_mode = runtime->modes.flight_mode;
    if (mission_result->event != VP_MISSION_EVENT_MISSION_COMPLETE &&
        mission_result->event != VP_MISSION_EVENT_MISSION_ABORTED) {
        return VP_RESULT_NOT_READY;
    }
    if (mission_result->recommendation == VP_MISSION_ACTION_NO_SAFE_GUIDANCE)
        return VP_RESULT_UNSUPPORTED;
    if (mission_result->recommendation == VP_MISSION_ACTION_NONE)
        return VP_RESULT_NOT_READY;
    if (runtime->modes.safety_state != VP_VEHICLE_ARMED ||
        readiness->critical_failsafe_active) {
        return VP_RESULT_NOT_READY;
    }
    switch (mission_result->recommendation) {
    case VP_MISSION_ACTION_REQUEST_RTL:
        requested_mode = VP_FLIGHT_MODE_RTL;
        break;
    case VP_MISSION_ACTION_REQUEST_LAND:
        requested_mode = VP_FLIGHT_MODE_LAND;
        break;
    default:
        return VP_RESULT_DATA_INVALID;
    }
    return vp_altitude_mode_runtime_select(runtime, requested_mode, readiness,
                                           current_altitude_m, out_transition);
}
