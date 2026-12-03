#ifndef VEGAPILOT_SYSTEM_MISSION_RECOMMENDATION_BINDING_H
#define VEGAPILOT_SYSTEM_MISSION_RECOMMENDATION_BINDING_H

#include "altitude_mode_runtime.h"
#include "../mission/mission.h"

/* Apply an explicit mission completion/abort recommendation through the
 * readiness-checked central mode runtime. Caller retries NOT_READY results. */
vp_result_t vp_mission_recommendation_binding_apply(
    const vp_mission_update_result_t *mission_result,
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_flight_mode_transition_t *out_transition);

#endif
