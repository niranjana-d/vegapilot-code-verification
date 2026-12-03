#ifndef VEGAPILOT_SYSTEM_MISSION_RECOMMENDATION_RUNTIME_H
#define VEGAPILOT_SYSTEM_MISSION_RECOMMENDATION_RUNTIME_H

#include "mission_recommendation_binding.h"

typedef struct {
    bool pending;
    vp_mission_update_result_t result;
} vp_mission_recommendation_runtime_t;

/* Stores only terminal RTL/LAND recommendations for retry until accepted. */
vp_result_t vp_mission_recommendation_runtime_initialize(
    vp_mission_recommendation_runtime_t *runtime);

vp_result_t vp_mission_recommendation_runtime_submit(
    vp_mission_recommendation_runtime_t *runtime,
    const vp_mission_update_result_t *mission_result);

/* Retry one pending recommendation through the guarded central mode runtime. */
vp_result_t vp_mission_recommendation_runtime_step(
    vp_mission_recommendation_runtime_t *runtime,
    vp_altitude_mode_runtime_t *mode_runtime,
    const vp_flight_readiness_t *readiness,
    float current_altitude_m,
    vp_flight_mode_transition_t *out_transition);

/* Call when mission execution is explicitly restarted or superseded. */
void vp_mission_recommendation_runtime_cancel(
    vp_mission_recommendation_runtime_t *runtime);

#endif
