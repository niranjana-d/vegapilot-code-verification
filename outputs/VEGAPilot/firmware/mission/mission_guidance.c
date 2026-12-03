#include "mission_guidance.h"

#include <math.h>
#include <string.h>

#include "../math/math_utils.h"

static bool finite_vec3(const vp_vec3f_t value)
{
    return vp_math_f32_is_finite(value.x) &&
           vp_math_f32_is_finite(value.y) &&
           vp_math_f32_is_finite(value.z);
}

static vp_result_t abort_for_invalid_navigation(
    vp_mission_t *mission,
    const vp_mission_guidance_input_t *input,
    vp_mission_guidance_output_t *output)
{
    const vp_mission_update_input_t update = {
        .auto_mission_mode_active = input->auto_mission_mode_active,
        .navigation_valid = false,
        .horizontal_distance_to_waypoint_m = 0.0f,
        .vertical_distance_to_waypoint_m = 0.0f,
        .speed_m_s = 0.0f,
        .required_conditions_met = input->required_conditions_met,
        .rtl_guidance_ready = input->rtl_guidance_ready,
        .land_guidance_ready = input->land_guidance_ready,
        .now_us = input->now_us,
    };
    return vp_mission_update(mission, &update, &output->mission);
}

vp_result_t vp_mission_guidance_step(
    vp_mission_t *mission,
    const vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    const vp_mission_guidance_input_t *input,
    vp_mission_guidance_output_t *out_output)
{
    vp_mission_guidance_output_t output = {0};
    vp_mission_waypoint_t waypoint;
    vp_mission_update_input_t mission_input;
    vp_vec3f_t delta;
    float speed_m_s;
    vp_result_t result;

    if (mission == NULL || navigation == NULL || position_controller == NULL ||
        input == NULL || out_output == NULL || !finite_vec3(input->position_ned_m) ||
        !finite_vec3(input->velocity_ned_m_s) ||
        !vp_math_f32_is_finite(input->dt_s) || input->dt_s <= 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (mission->state != VP_MISSION_STATE_ACTIVE) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (!input->navigation_valid || !input->velocity_valid) {
        result = abort_for_invalid_navigation(mission, input, &output);
        *out_output = output;
        return result;
    }

    result = vp_mission_readback(mission, mission->current_sequence, &waypoint);
    if (result != VP_RESULT_OK) {
        return result;
    }
    result = vp_navigation_geodetic_to_ned(navigation, &waypoint.position,
                                            &output.target_position_ned_m);
    if (result != VP_RESULT_OK) {
        result = abort_for_invalid_navigation(mission, input, &output);
        *out_output = output;
        return result;
    }

    delta = vp_vec3f_subtract(output.target_position_ned_m,
                              input->position_ned_m);
    output.horizontal_distance_to_waypoint_m = hypotf(delta.x, delta.y);
    output.vertical_distance_to_waypoint_m = fabsf(delta.z);
    if (vp_vec3f_norm(input->velocity_ned_m_s, &speed_m_s) != VP_RESULT_OK ||
        !vp_math_f32_is_finite(output.horizontal_distance_to_waypoint_m) ||
        !vp_math_f32_is_finite(output.vertical_distance_to_waypoint_m) ||
        !vp_math_f32_is_finite(speed_m_s)) {
        return VP_RESULT_DATA_INVALID;
    }
    output.speed_m_s = speed_m_s;
    mission_input.auto_mission_mode_active = input->auto_mission_mode_active;
    mission_input.navigation_valid = true;
    mission_input.horizontal_distance_to_waypoint_m =
        output.horizontal_distance_to_waypoint_m;
    mission_input.vertical_distance_to_waypoint_m =
        output.vertical_distance_to_waypoint_m;
    mission_input.speed_m_s = output.speed_m_s;
    mission_input.required_conditions_met = input->required_conditions_met;
    mission_input.rtl_guidance_ready = input->rtl_guidance_ready;
    mission_input.land_guidance_ready = input->land_guidance_ready;
    mission_input.now_us = input->now_us;
    result = vp_mission_update(mission, &mission_input, &output.mission);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }

    /* Never emit a setpoint for a waypoint that just advanced or aborted. */
    if (output.mission.event != VP_MISSION_EVENT_NONE ||
        mission->state != VP_MISSION_STATE_ACTIVE) {
        *out_output = output;
        return VP_RESULT_OK;
    }
    result = vp_position_controller_step(position_controller,
                                         output.target_position_ned_m,
                                         input->position_ned_m,
                                         input->dt_s, &output.position);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    output.target_valid = true;
    *out_output = output;
    return VP_RESULT_OK;
}
