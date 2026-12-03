#include "rtl_landing_runtime_binding.h"

#include <stddef.h>

static void clear_landing_confirmation(vp_failsafe_input_t *failsafe_input)
{
    failsafe_input->landing_confirmation_valid = false;
    failsafe_input->landing_confirmed = false;
}

vp_result_t vp_rtl_landing_runtime_step(
    const vp_navigation_t *navigation,
    vp_rtl_guidance_t *rtl_guidance,
    vp_landing_guidance_t *landing_guidance,
    vp_position_controller_t *position_controller,
    vp_altitude_controller_t *altitude_controller,
    const vp_rtl_guidance_input_t *rtl_input,
    const vp_landing_guidance_input_t *landing_input,
    const float ground_altitude_m,
    vp_failsafe_input_t *failsafe_input,
    vp_rtl_landing_runtime_output_t *out_output)
{
    vp_rtl_landing_runtime_output_t output = {0};
    vp_rtl_guidance_t rtl_candidate;
    vp_landing_guidance_t landing_candidate;
    vp_position_controller_t position_candidate;
    vp_altitude_controller_t altitude_candidate;
    vp_failsafe_input_t failsafe_candidate;
    vp_result_t result;

    if (navigation == NULL || rtl_guidance == NULL || landing_guidance == NULL ||
        position_controller == NULL || altitude_controller == NULL ||
        rtl_input == NULL || landing_input == NULL || failsafe_input == NULL ||
        out_output == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (rtl_guidance->config.horizontal_acceptance_radius_m >
        landing_guidance->config.horizontal_acceptance_radius_m) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    rtl_candidate = *rtl_guidance;
    landing_candidate = *landing_guidance;
    position_candidate = *position_controller;
    altitude_candidate = *altitude_controller;
    failsafe_candidate = *failsafe_input;

    if (landing_candidate.phase != VP_LANDING_PHASE_INACTIVE) {
        output.rtl.phase = rtl_candidate.phase;
        if (rtl_candidate.phase == VP_RTL_PHASE_COMPLETE)
            output.rtl.event = VP_RTL_EVENT_LAND_HANDOFF;
        output.landing_active = true;
        result = vp_landing_runtime_step(
            &landing_candidate, &position_candidate, &altitude_candidate,
            landing_input, &failsafe_candidate, &output.landing);
        output.landing_status = result;
        if (landing_candidate.phase == VP_LANDING_PHASE_FAULT)
            failsafe_candidate.land_guidance_ready = false;
        *landing_guidance = landing_candidate;
        *position_controller = position_candidate;
        *altitude_controller = altitude_candidate;
        *failsafe_input = failsafe_candidate;
        *out_output = output;
        return result;
    }

    if (rtl_candidate.phase == VP_RTL_PHASE_COMPLETE) {
        output.rtl.phase = VP_RTL_PHASE_COMPLETE;
        output.rtl.event = VP_RTL_EVENT_LAND_HANDOFF;
        output.rtl_status = VP_RESULT_OK;
    } else {
        output.rtl_status = vp_rtl_guidance_step(
            &rtl_candidate, &position_candidate, rtl_input, &output.rtl);
        if (output.rtl_status != VP_RESULT_OK) {
            clear_landing_confirmation(&failsafe_candidate);
            if (rtl_candidate.phase == VP_RTL_PHASE_FAULT) {
                failsafe_candidate.rtl_guidance_ready = false;
                *rtl_guidance = rtl_candidate;
            }
            *failsafe_input = failsafe_candidate;
            *out_output = output;
            return output.rtl_status;
        }
    }

    if (output.rtl.event != VP_RTL_EVENT_LAND_HANDOFF) {
        clear_landing_confirmation(&failsafe_candidate);
        *rtl_guidance = rtl_candidate;
        *position_controller = position_candidate;
        *failsafe_input = failsafe_candidate;
        *out_output = output;
        return VP_RESULT_OK;
    }

    result = vp_landing_guidance_start(
        &landing_candidate, navigation, landing_input->position_ned_m,
        landing_input->altitude_m, ground_altitude_m, landing_input->now_us);
    if (result != VP_RESULT_OK) {
        clear_landing_confirmation(&failsafe_candidate);
        landing_candidate.phase = VP_LANDING_PHASE_FAULT;
        output.landing.phase = VP_LANDING_PHASE_FAULT;
        output.landing.event = VP_LANDING_EVENT_NO_SAFE_GUIDANCE;
        output.landing_status = result;
        failsafe_candidate.land_guidance_ready = false;
        failsafe_candidate.rtl_guidance_ready = false;
        *rtl_guidance = rtl_candidate;
        *landing_guidance = landing_candidate;
        *failsafe_input = failsafe_candidate;
        *out_output = output;
        return result;
    }

    output.landing_active = true;
    result = vp_landing_runtime_step(
        &landing_candidate, &position_candidate, &altitude_candidate,
        landing_input, &failsafe_candidate, &output.landing);
    output.landing_status = result;
    if (landing_candidate.phase == VP_LANDING_PHASE_FAULT)
        failsafe_candidate.land_guidance_ready = false;

    *rtl_guidance = rtl_candidate;
    *landing_guidance = landing_candidate;
    *position_controller = position_candidate;
    *altitude_controller = altitude_candidate;
    *failsafe_input = failsafe_candidate;
    *out_output = output;
    return result;
}
