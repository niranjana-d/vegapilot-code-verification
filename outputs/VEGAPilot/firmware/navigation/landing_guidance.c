#include "landing_guidance.h"

#include <math.h>
#include <string.h>

#include "../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static void landing_fault(vp_landing_guidance_t *guidance,
                          vp_landing_guidance_output_t *output)
{
    guidance->phase = VP_LANDING_PHASE_FAULT;
    output->phase = VP_LANDING_PHASE_FAULT;
    output->event = VP_LANDING_EVENT_NO_SAFE_GUIDANCE;
}

vp_result_t vp_landing_guidance_initialize(
    const vp_landing_guidance_config_t *config,
    vp_landing_guidance_t *out_guidance)
{
    if (config == NULL || out_guidance == NULL ||
        !vp_math_f32_is_finite(config->horizontal_acceptance_radius_m) ||
        config->horizontal_acceptance_radius_m <= 0.0f ||
        !vp_math_f32_is_finite(config->flare_height_above_ground_m) ||
        config->flare_height_above_ground_m <= 0.0f ||
        !vp_math_f32_is_finite(config->descent_rate_m_s) ||
        config->descent_rate_m_s <= 0.0f ||
        !vp_math_f32_is_finite(config->flare_descent_rate_m_s) ||
        config->flare_descent_rate_m_s <= 0.0f ||
        config->flare_descent_rate_m_s > config->descent_rate_m_s ||
        !vp_math_f32_is_finite(
            config->maximum_touchdown_vertical_speed_m_s) ||
        config->maximum_touchdown_vertical_speed_m_s <= 0.0f ||
        !vp_math_f32_is_finite(config->maximum_step_dt_s) ||
        config->maximum_step_dt_s <= 0.0f ||
        config->touchdown_confirmation_us == 0U ||
        config->maximum_landing_duration_us == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_guidance, 0, sizeof(*out_guidance));
    out_guidance->config = *config;
    out_guidance->phase = VP_LANDING_PHASE_INACTIVE;
    return VP_RESULT_OK;
}

vp_result_t vp_landing_guidance_start(
    vp_landing_guidance_t *guidance,
    const vp_navigation_t *navigation,
    vp_vec3f_t current_position_ned_m,
    float current_altitude_m,
    float ground_altitude_m,
    uint64_t now_us)
{
    float horizontal_distance;
    if (guidance == NULL || navigation == NULL ||
        !finite_vec3(current_position_ned_m) ||
        !vp_math_f32_is_finite(current_altitude_m) ||
        !vp_math_f32_is_finite(ground_altitude_m)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (guidance->phase != VP_LANDING_PHASE_INACTIVE ||
        !navigation->home.valid) {
        return VP_RESULT_NOT_READY;
    }
    horizontal_distance = hypotf(current_position_ned_m.x,
                                 current_position_ned_m.y);
    if (!vp_math_f32_is_finite(horizontal_distance)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (horizontal_distance >
        guidance->config.horizontal_acceptance_radius_m) {
        return VP_RESULT_NOT_READY;
    }
    if (current_altitude_m < ground_altitude_m) {
        return VP_RESULT_DATA_INVALID;
    }
    guidance->ground_altitude_m = ground_altitude_m;
    guidance->target_altitude_m = current_altitude_m;
    guidance->started_us = now_us;
    guidance->last_update_us = now_us;
    guidance->phase = current_altitude_m - ground_altitude_m <=
            guidance->config.flare_height_above_ground_m
        ? VP_LANDING_PHASE_FLARE : VP_LANDING_PHASE_DESCEND;
    guidance->touchdown_timer_valid = false;
    return VP_RESULT_OK;
}

vp_result_t vp_landing_guidance_step(
    vp_landing_guidance_t *guidance,
    const vp_landing_guidance_input_t *input,
    vp_landing_guidance_output_t *out_output)
{
    vp_landing_guidance_output_t output = {0};
    float horizontal_distance;
    float vertical_speed;
    float rate;
    float dt_s;

    if (guidance == NULL || input == NULL || out_output == NULL ||
        !vp_math_f32_is_finite(input->dt_s) || input->dt_s <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    output.phase = guidance->phase;
    if (guidance->phase == VP_LANDING_PHASE_INACTIVE) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (guidance->phase == VP_LANDING_PHASE_COMPLETE) {
        /* Keep confirmation asserted so safe-output/disarm can be retried. */
        output.event = VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED;
        output.phase = VP_LANDING_PHASE_COMPLETE;
        *out_output = output;
        return VP_RESULT_OK;
    }
    if (guidance->phase == VP_LANDING_PHASE_FAULT) {
        output.event = VP_LANDING_EVENT_NO_SAFE_GUIDANCE;
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (guidance->phase != VP_LANDING_PHASE_DESCEND &&
        guidance->phase != VP_LANDING_PHASE_FLARE &&
        guidance->phase != VP_LANDING_PHASE_TOUCHDOWN_CONFIRM) {
        landing_fault(guidance, &output);
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (!input->navigation_valid || !input->altitude_valid ||
        !input->vertical_state_valid ||
        !finite_vec3(input->position_ned_m) ||
        !vp_math_f32_is_finite(input->altitude_m) ||
        !vp_math_f32_is_finite(input->vertical_velocity_m_s) ||
        input->dt_s > guidance->config.maximum_step_dt_s ||
        input->now_us < guidance->last_update_us ||
        input->now_us < guidance->started_us ||
        input->now_us - guidance->started_us >=
            guidance->config.maximum_landing_duration_us) {
        landing_fault(guidance, &output);
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    guidance->last_update_us = input->now_us;

    horizontal_distance = hypotf(input->position_ned_m.x,
                                 input->position_ned_m.y);
    if (!vp_math_f32_is_finite(horizontal_distance)) {
        landing_fault(guidance, &output);
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    output.horizontal_target_ned_m = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    if (horizontal_distance >
        guidance->config.horizontal_acceptance_radius_m) {
        /* Return to the home footprint at current altitude before descending. */
        guidance->target_altitude_m = input->altitude_m;
        guidance->touchdown_timer_valid = false;
        output.target_altitude_m = input->altitude_m;
        output.target_valid = true;
        *out_output = output;
        return VP_RESULT_OK;
    }

    vertical_speed = fabsf(input->vertical_velocity_m_s);
    if (input->touchdown_detected &&
        input->altitude_m <= guidance->ground_altitude_m +
            guidance->config.flare_height_above_ground_m &&
        vertical_speed <= guidance->config.maximum_touchdown_vertical_speed_m_s) {
        if (!guidance->touchdown_timer_valid) {
            guidance->touchdown_timer_valid = true;
            guidance->touchdown_started_us = input->now_us;
            guidance->touchdown_hold_altitude_m = input->altitude_m;
            guidance->target_altitude_m = input->altitude_m;
        } else if (input->now_us < guidance->touchdown_started_us) {
            landing_fault(guidance, &output);
            *out_output = output;
            return VP_RESULT_DATA_INVALID;
        } else if (input->now_us - guidance->touchdown_started_us >=
                   guidance->config.touchdown_confirmation_us) {
            guidance->phase = VP_LANDING_PHASE_COMPLETE;
            output.phase = guidance->phase;
            output.event = VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED;
            *out_output = output;
            return VP_RESULT_OK;
        }
        guidance->phase = VP_LANDING_PHASE_TOUCHDOWN_CONFIRM;
        output.phase = guidance->phase;
        output.target_altitude_m = guidance->touchdown_hold_altitude_m;
        output.target_valid = true;
        *out_output = output;
        return VP_RESULT_OK;
    }

    guidance->touchdown_timer_valid = false;
    if (guidance->phase == VP_LANDING_PHASE_TOUCHDOWN_CONFIRM) {
        guidance->phase = input->altitude_m - guidance->ground_altitude_m <=
                guidance->config.flare_height_above_ground_m
            ? VP_LANDING_PHASE_FLARE : VP_LANDING_PHASE_DESCEND;
    }
    if (input->altitude_m - guidance->ground_altitude_m <=
        guidance->config.flare_height_above_ground_m) {
        guidance->phase = VP_LANDING_PHASE_FLARE;
    }
    rate = guidance->phase == VP_LANDING_PHASE_FLARE
        ? guidance->config.flare_descent_rate_m_s
        : guidance->config.descent_rate_m_s;
    dt_s = input->dt_s;
    guidance->target_altitude_m -= rate * dt_s;
    if (!vp_math_f32_is_finite(guidance->target_altitude_m)) {
        landing_fault(guidance, &output);
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }
    if (guidance->target_altitude_m < guidance->ground_altitude_m) {
        guidance->target_altitude_m = guidance->ground_altitude_m;
    }
    output.target_altitude_m = guidance->target_altitude_m;
    output.target_valid = true;
    output.phase = guidance->phase;
    *out_output = output;
    return VP_RESULT_OK;
}
