#ifndef VEGAPILOT_SYSTEM_MISSION_PROGRESS_RUNTIME_BINDING_H
#define VEGAPILOT_SYSTEM_MISSION_PROGRESS_RUNTIME_BINDING_H

#include "mission_control_binding.h"
#include "mission_progress_outbox.h"

/* Caller-owned scratch; serialize calls through one runtime instance. */
typedef struct {
    vp_mission_control_binding_t control_workspace;
    vp_mission_t mission_candidate;
    vp_position_controller_t position_candidate;
    vp_velocity_controller_t velocity_candidate;
    vp_mission_progress_outbox_t outbox_candidate;
} vp_mission_progress_runtime_binding_t;

/*
 * Atomically advance mission/control state and retain any committed progress
 * event. On failure, mission, controllers, and outbox all remain unchanged.
 */
vp_result_t vp_mission_progress_runtime_binding_step(
    vp_mission_progress_runtime_binding_t *binding,
    vp_mission_t *mission,
    const vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    vp_velocity_controller_t *velocity_controller,
    vp_mission_progress_outbox_t *outbox,
    const vp_mission_guidance_input_t *input,
    vp_mission_control_output_t *out_output);

#endif
