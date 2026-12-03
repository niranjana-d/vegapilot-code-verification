#include "landing_controller_binding.h"

#include <stddef.h>

#include "../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

vp_result_t vp_landing_controller_binding_step(
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_landing_guidance_output_t *guidance_output,
    const vp_landing_controller_binding_input_t *input,
    vp_landing_controller_binding_output_t *out_output)
{
    vp_landing_controller_binding_output_t output = {0};
    vp_position_controller_t position_candidate;
    vp_altitude_controller_t altitude_candidate;
    vp_position_controller_output_t position_output;
    vp_altitude_controller_output_t altitude_output;
    vp_vec3f_t horizontal_target;
    vp_result_t result;

    if (position_controller == NULL || altitude_controller == NULL ||
        guidance_output == NULL || input == NULL || out_output == NULL ||
        !finite_vec3(input->position_ned_m) ||
        !vp_math_f32_is_finite(input->altitude_m) ||
        !vp_math_f32_is_finite(input->vertical_velocity_m_s) ||
        !vp_math_f32_is_finite(input->dt_s) || input->dt_s <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (guidance_output->event == VP_LANDING_EVENT_NO_SAFE_GUIDANCE ||
        (guidance_output->event != VP_LANDING_EVENT_NONE &&
         guidance_output->event != VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED))
        return VP_RESULT_DATA_INVALID;
    if (!input->navigation_valid || !input->altitude_valid ||
        !input->vertical_state_valid) {
        return VP_RESULT_NOT_READY;
    }
    if (guidance_output->event != VP_LANDING_EVENT_NONE)
        return VP_RESULT_DATA_INVALID;
    if (!guidance_output->target_valid ||
        (guidance_output->phase != VP_LANDING_PHASE_DESCEND &&
         guidance_output->phase != VP_LANDING_PHASE_FLARE &&
         guidance_output->phase != VP_LANDING_PHASE_TOUCHDOWN_CONFIRM)) {
        return VP_RESULT_NOT_READY;
    }

    position_candidate = *position_controller;
    altitude_candidate = *altitude_controller;
    horizontal_target = guidance_output->horizontal_target_ned_m;
    /* Vertical position is owned by the altitude cascade during landing. */
    horizontal_target.z = input->position_ned_m.z;
    result = vp_pid_reset(&position_candidate.axis[VP_POSITION_AXIS_DOWN]);
    if (result != VP_RESULT_OK) return result;
    position_candidate.previous_velocity_setpoint_ned_m_s.z = 0.0f;
    result = vp_position_controller_step(
        &position_candidate, horizontal_target, input->position_ned_m,
        input->dt_s, &position_output);
    if (result != VP_RESULT_OK) return result;
    result = vp_altitude_controller_step(
        &altitude_candidate, guidance_output->target_altitude_m,
        input->altitude_m, input->vertical_velocity_m_s,
        input->altitude_valid, input->vertical_state_valid, input->dt_s,
        &altitude_output);
    if (result != VP_RESULT_OK) return result;

    position_output.velocity_setpoint_ned_m_s.z = 0.0f;
    position_output.axis_output[VP_POSITION_AXIS_DOWN] = (vp_pid_output_t){0};
    position_output.velocity_limited_axes &=
        ~VP_POSITION_VELOCITY_LIMITED_DOWN;
    position_candidate.previous_velocity_setpoint_ned_m_s.z = 0.0f;
    result = vp_pid_reset(&position_candidate.axis[VP_POSITION_AXIS_DOWN]);
    if (result != VP_RESULT_OK) return result;

    output.target_applied = true;
    output.position = position_output;
    output.altitude = altitude_output;
    *position_controller = position_candidate;
    *altitude_controller = altitude_candidate;
    *out_output = output;
    return VP_RESULT_OK;
}
