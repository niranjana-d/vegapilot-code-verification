#include "position_hold_binding.h"

#include <math.h>
#include <string.h>

static bool finite_vec3(vp_vec3f_t value)
{
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

vp_result_t vp_position_hold_binding_initialize(
    const vp_position_hold_binding_config_t *config,
    vp_position_hold_binding_t *out_binding)
{
    vp_position_hold_binding_t binding;
    vp_result_t result;
    if (config == 0 || out_binding == 0 || !isfinite(config->minimum_dt_s) ||
        config->minimum_dt_s <= 0.0f || !isfinite(config->maximum_dt_s) ||
        config->maximum_dt_s < config->minimum_dt_s) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(&binding, 0, sizeof(binding));
    binding.config = *config;
    result = vp_position_controller_initialize(
        &config->position_controller, &binding.position_candidate);
    if (result != VP_RESULT_OK) return result;
    result = vp_velocity_controller_initialize(
        &config->velocity_controller, &binding.velocity_candidate);
    if (result != VP_RESULT_OK) return result;
    (void)vp_position_controller_set_enabled(&binding.position_candidate, true);
    (void)vp_velocity_controller_set_enabled(&binding.velocity_candidate, true);
    *out_binding = binding;
    return VP_RESULT_OK;
}

void vp_position_hold_binding_reset(vp_position_hold_binding_t *binding)
{
    if (binding == 0) return;
    (void)vp_position_controller_reset(&binding->position_candidate);
    (void)vp_velocity_controller_reset(&binding->velocity_candidate);
    binding->hold_position_ned_m = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    binding->target_valid = false;
    binding->was_armed_in_position_hold = false;
}

vp_result_t vp_position_hold_binding_step(
    vp_position_hold_binding_t *binding,
    const vp_position_hold_binding_input_t *input,
    vp_position_hold_binding_output_t *out_output)
{
    vp_position_hold_binding_output_t output;
    vp_position_controller_t position_candidate;
    vp_velocity_controller_t velocity_candidate;
    vp_vec3f_t hold_position;
    bool target_valid;
    vp_result_t result;

    if (binding == 0 || input == 0 || out_output == 0 || input->mode == 0 ||
        (int32_t)input->mode->safety_state < 0 ||
        input->mode->safety_state > VP_VEHICLE_ARMED ||
        (int32_t)input->mode->flight_mode < 0 ||
        input->mode->flight_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(&output, 0, sizeof(output));
    if (input->mode->flight_mode != VP_FLIGHT_MODE_POS_HOLD) {
        vp_position_hold_binding_reset(binding);
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (input->mode->safety_state != VP_VEHICLE_ARMED ||
        !input->mode->mode_ready || !input->navigation_valid ||
        !input->position_valid || !input->velocity_valid) {
        if (input->mode->safety_state != VP_VEHICLE_ARMED) {
            vp_position_hold_binding_reset(binding);
        }
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (!isfinite(input->dt_s) ||
        input->dt_s < binding->config.minimum_dt_s ||
        input->dt_s > binding->config.maximum_dt_s ||
        !finite_vec3(input->position_ned_m) ||
        !finite_vec3(input->velocity_ned_m_s)) {
        *out_output = output;
        return VP_RESULT_DATA_INVALID;
    }

    hold_position = binding->hold_position_ned_m;
    target_valid = binding->target_valid;
    if (!binding->was_armed_in_position_hold || !target_valid) {
        hold_position = input->position_ned_m;
        target_valid = true;
    }
    position_candidate = binding->position_candidate;
    velocity_candidate = binding->velocity_candidate;

    result = vp_position_controller_step(&position_candidate, hold_position,
                                         input->position_ned_m, input->dt_s,
                                         &output.position);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_velocity_controller_step(
        &velocity_candidate, output.position.velocity_setpoint_ned_m_s,
        input->velocity_ned_m_s, input->dt_s, &output.velocity);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }

    binding->hold_position_ned_m = hold_position;
    binding->target_valid = target_valid;
    binding->was_armed_in_position_hold = true;
    binding->position_candidate = position_candidate;
    binding->velocity_candidate = velocity_candidate;
    output.hold_position_ned_m = hold_position;
    output.acceleration_setpoint_valid = true;
    *out_output = output;
    return VP_RESULT_OK;
}
