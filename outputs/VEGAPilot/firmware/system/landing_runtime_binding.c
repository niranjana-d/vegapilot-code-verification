#include "landing_runtime_binding.h"

#include <stddef.h>

static vp_landing_controller_binding_input_t controller_input_from_guidance(
    const vp_landing_guidance_input_t *input)
{
    vp_landing_controller_binding_input_t controller_input = {0};
    controller_input.navigation_valid = input->navigation_valid;
    controller_input.altitude_valid = input->altitude_valid;
    controller_input.vertical_state_valid = input->vertical_state_valid;
    controller_input.position_ned_m = input->position_ned_m;
    controller_input.altitude_m = input->altitude_m;
    controller_input.vertical_velocity_m_s = input->vertical_velocity_m_s;
    controller_input.dt_s = input->dt_s;
    return controller_input;
}

static void clear_landing_confirmation(vp_failsafe_input_t *failsafe_input)
{
    failsafe_input->landing_confirmation_valid = false;
    failsafe_input->landing_confirmed = false;
}

vp_result_t vp_landing_runtime_step(
    vp_landing_guidance_t *guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_landing_guidance_input_t *input,
    vp_failsafe_input_t *failsafe_input,
    vp_landing_runtime_output_t *out_output)
{
    vp_landing_guidance_t guidance_candidate;
    vp_position_controller_t position_candidate;
    vp_altitude_controller_t altitude_candidate;
    vp_failsafe_input_t failsafe_candidate;
    vp_landing_runtime_output_t output = {0};
    vp_landing_controller_binding_input_t controller_input;
    vp_result_t result;

    if (guidance == NULL || position_controller == NULL ||
        altitude_controller == NULL || input == NULL ||
        failsafe_input == NULL || out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    guidance_candidate = *guidance;
    position_candidate = *position_controller;
    altitude_candidate = *altitude_controller;
    failsafe_candidate = *failsafe_input;
    result = vp_landing_guidance_step(&guidance_candidate, input,
                                      &output.guidance);
    if (result == VP_RESULT_NOT_READY) {
        clear_landing_confirmation(&failsafe_candidate);
        *failsafe_input = failsafe_candidate;
        *out_output = output;
        return result;
    }
    if (result != VP_RESULT_OK) {
        clear_landing_confirmation(&failsafe_candidate);
        if (guidance_candidate.phase == VP_LANDING_PHASE_FAULT) {
            *guidance = guidance_candidate;
        }
        *failsafe_input = failsafe_candidate;
        *out_output = output;
        return result;
    }

    if (output.guidance.target_valid) {
        controller_input = controller_input_from_guidance(input);
        result = vp_landing_controller_binding_step(
            &position_candidate, &altitude_candidate, &output.guidance,
            &controller_input, &output.controllers);
        if (result != VP_RESULT_OK) {
            clear_landing_confirmation(&failsafe_candidate);
            output.guidance.target_valid = false;
            if (result != VP_RESULT_NOT_READY) {
                guidance_candidate.phase = VP_LANDING_PHASE_FAULT;
                output.guidance.phase = VP_LANDING_PHASE_FAULT;
                output.guidance.event = VP_LANDING_EVENT_NO_SAFE_GUIDANCE;
                output.guidance.target_valid = false;
                *guidance = guidance_candidate;
            }
            *failsafe_input = failsafe_candidate;
            *out_output = output;
            return result;
        }
    }

    result = vp_landing_confirmation_bind_failsafe(&output.guidance,
                                                   &failsafe_candidate);
    if (result != VP_RESULT_OK) return result;

    *guidance = guidance_candidate;
    *position_controller = position_candidate;
    *altitude_controller = altitude_candidate;
    *failsafe_input = failsafe_candidate;
    *out_output = output;
    return VP_RESULT_OK;
}
