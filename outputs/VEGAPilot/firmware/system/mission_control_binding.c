#include "mission_control_binding.h"

#include <string.h>

vp_result_t vp_mission_control_binding_step(
    vp_mission_control_binding_t *binding,
    vp_mission_t *mission,
    const vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    vp_velocity_controller_t *velocity_controller,
    const vp_mission_guidance_input_t *input,
    vp_mission_control_output_t *out_output)
{
    vp_mission_control_output_t output;
    vp_result_t result;

    if (binding == 0 || mission == 0 || navigation == 0 ||
        position_controller == 0 ||
        velocity_controller == 0 || input == 0 || out_output == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(&output, 0, sizeof(output));
    binding->mission_candidate = *mission;
    binding->position_candidate = *position_controller;
    binding->velocity_candidate = *velocity_controller;

    result = vp_mission_guidance_step(&binding->mission_candidate, navigation,
                                      &binding->position_candidate, input,
                                      &output.guidance);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }

    if (output.guidance.target_valid) {
        result = vp_velocity_controller_step(
            &binding->velocity_candidate,
            output.guidance.position.velocity_setpoint_ned_m_s,
            input->velocity_ned_m_s, input->dt_s, &output.velocity);
        if (result != VP_RESULT_OK) {
            *out_output = output;
            return result;
        }
        output.acceleration_setpoint_valid = true;
    }

    *mission = binding->mission_candidate;
    *position_controller = binding->position_candidate;
    if (output.acceleration_setpoint_valid) {
        *velocity_controller = binding->velocity_candidate;
    }
    *out_output = output;
    return VP_RESULT_OK;
}
