#include "rtl_guidance.h"

#include <math.h>
#include <string.h>

#include "../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static void enter_fault(vp_rtl_guidance_t *guidance,
                        vp_rtl_guidance_output_t *output)
{
    guidance->phase = VP_RTL_PHASE_FAULT;
    output->phase = VP_RTL_PHASE_FAULT;
    output->event = VP_RTL_EVENT_NO_SAFE_GUIDANCE;
}

vp_result_t vp_rtl_guidance_initialize(
    const vp_rtl_guidance_config_t *config,
    vp_rtl_guidance_t *out_guidance)
{
    if (config == NULL || out_guidance == NULL ||
        !vp_math_f32_is_finite(config->altitude_above_home_m) ||
        config->altitude_above_home_m <= 0.0f ||
        !vp_math_f32_is_finite(config->horizontal_acceptance_radius_m) ||
        config->horizontal_acceptance_radius_m <= 0.0f ||
        !vp_math_f32_is_finite(config->vertical_acceptance_tolerance_m) ||
        config->vertical_acceptance_tolerance_m <= 0.0f ||
        config->maximum_phase_duration_us == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_guidance, 0, sizeof(*out_guidance));
    out_guidance->config = *config;
    out_guidance->phase = VP_RTL_PHASE_INACTIVE;
    return VP_RESULT_OK;
}

vp_result_t vp_rtl_guidance_start(vp_rtl_guidance_t *guidance,
                                  const vp_navigation_t *navigation,
                                  vp_vec3f_t current_position_ned_m,
                                  uint64_t now_us)
{
    float target_down_m;
    if (guidance == NULL || navigation == NULL ||
        !finite_vec3(current_position_ned_m)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    target_down_m = -guidance->config.altitude_above_home_m;
    if (!navigation->home.valid) {
        return VP_RESULT_NOT_READY;
    }
    if (guidance->phase != VP_RTL_PHASE_INACTIVE) {
        return VP_RESULT_NOT_READY;
    }
    guidance->climb_hold_position_ned_m = current_position_ned_m;
    guidance->phase = current_position_ned_m.z > target_down_m
        ? VP_RTL_PHASE_CLIMB : VP_RTL_PHASE_RETURN;
    guidance->phase_started_us = now_us;
    return VP_RESULT_OK;
}

vp_result_t vp_rtl_guidance_step(
    vp_rtl_guidance_t *guidance,
    vp_position_controller_t *position_controller,
    const vp_rtl_guidance_input_t *input,
    vp_rtl_guidance_output_t *out_output)
{
    vp_rtl_guidance_output_t output = {0};
    vp_vec3f_t target;
    vp_result_t result;

    if (guidance == NULL || position_controller == NULL || input == NULL ||
        out_output == NULL || !finite_vec3(input->position_ned_m) ||
        !vp_math_f32_is_finite(input->dt_s) || input->dt_s <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    output.phase = guidance->phase;
    if (guidance->phase == VP_RTL_PHASE_INACTIVE ||
        guidance->phase == VP_RTL_PHASE_COMPLETE) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (guidance->phase == VP_RTL_PHASE_FAULT) {
        output.event = VP_RTL_EVENT_NO_SAFE_GUIDANCE;
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (guidance->phase != VP_RTL_PHASE_CLIMB &&
        guidance->phase != VP_RTL_PHASE_RETURN) {
        enter_fault(guidance, &output);
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (!input->navigation_valid || input->now_us < guidance->phase_started_us ||
        input->now_us - guidance->phase_started_us >=
            guidance->config.maximum_phase_duration_us) {
        enter_fault(guidance, &output);
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }

    if (guidance->phase == VP_RTL_PHASE_CLIMB) {
        const float target_down_m = -guidance->config.altitude_above_home_m;
        target = guidance->climb_hold_position_ned_m;
        target.z = target_down_m;
        if (input->position_ned_m.z <= target_down_m +
                guidance->config.vertical_acceptance_tolerance_m) {
            guidance->phase = VP_RTL_PHASE_RETURN;
            guidance->phase_started_us = input->now_us;
            target = (vp_vec3f_t){0.0f, 0.0f, target_down_m};
            output.phase = guidance->phase;
        }
    } else {
        float horizontal_distance;
        target = (vp_vec3f_t){0.0f, 0.0f,
                              -guidance->config.altitude_above_home_m};
        horizontal_distance = hypotf(input->position_ned_m.x,
                                     input->position_ned_m.y);
        if (!vp_math_f32_is_finite(horizontal_distance)) {
            enter_fault(guidance, &output);
            *out_output = output;
            return VP_RESULT_DATA_INVALID;
        }
        if (horizontal_distance <=
                guidance->config.horizontal_acceptance_radius_m &&
            fabsf(input->position_ned_m.z - target.z) <=
                guidance->config.vertical_acceptance_tolerance_m) {
            if (!input->land_guidance_ready) {
                enter_fault(guidance, &output);
                *out_output = output;
                return VP_RESULT_NOT_READY;
            }
            guidance->phase = VP_RTL_PHASE_COMPLETE;
            output.phase = guidance->phase;
            output.event = VP_RTL_EVENT_LAND_HANDOFF;
            *out_output = output;
            return VP_RESULT_OK;
        }
    }

    result = vp_position_controller_step(position_controller, target,
                                         input->position_ned_m, input->dt_s,
                                         &output.position);
    if (result != VP_RESULT_OK) {
        output.phase = guidance->phase;
        *out_output = output;
        return result;
    }
    output.target_position_ned_m = target;
    output.target_valid = true;
    output.phase = guidance->phase;
    *out_output = output;
    return VP_RESULT_OK;
}
