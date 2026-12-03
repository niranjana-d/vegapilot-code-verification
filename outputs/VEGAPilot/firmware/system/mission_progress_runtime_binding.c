#include "mission_progress_runtime_binding.h"

#include <string.h>

vp_result_t vp_mission_progress_runtime_binding_step(
    vp_mission_progress_runtime_binding_t *binding,
    vp_mission_t *mission,
    const vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    vp_velocity_controller_t *velocity_controller,
    vp_mission_progress_outbox_t *outbox,
    const vp_mission_guidance_input_t *input,
    vp_mission_control_output_t *out_output)
{
    vp_mission_control_output_t output;
    vp_result_t result;
    vp_result_t observe_result;

    if (binding == 0 || mission == 0 || navigation == 0 ||
        position_controller == 0 || velocity_controller == 0 ||
        outbox == 0 || input == 0 || out_output == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    binding->mission_candidate = *mission;
    binding->position_candidate = *position_controller;
    binding->velocity_candidate = *velocity_controller;
    binding->outbox_candidate = *outbox;

    result = vp_mission_control_binding_step(
        &binding->control_workspace, &binding->mission_candidate, navigation,
        &binding->position_candidate, &binding->velocity_candidate, input,
        &output);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }

    observe_result = vp_mission_progress_outbox_observe(
        &binding->outbox_candidate, &output.guidance.mission,
        binding->mission_candidate.committed_count);
    if (output.guidance.mission.event == VP_MISSION_EVENT_WAYPOINT_REACHED ||
        output.guidance.mission.event == VP_MISSION_EVENT_MISSION_COMPLETE) {
        if (observe_result != VP_RESULT_OK) {
            *out_output = output;
            return observe_result;
        }
    } else if (output.guidance.mission.event == VP_MISSION_EVENT_NONE ||
               output.guidance.mission.event == VP_MISSION_EVENT_MISSION_ABORTED) {
        if (observe_result != VP_RESULT_NOT_READY) {
            *out_output = output;
            return observe_result;
        }
    } else {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }

    *mission = binding->mission_candidate;
    *position_controller = binding->position_candidate;
    *velocity_controller = binding->velocity_candidate;
    *outbox = binding->outbox_candidate;
    *out_output = output;
    return VP_RESULT_OK;
}
