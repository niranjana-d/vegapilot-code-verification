#include "autonomous_control_binding.h"

#include <math.h>
#include <string.h>

static bool autonomous_mode_valid(vp_flight_mode_t mode)
{
    return mode == VP_FLIGHT_MODE_ALT_HOLD ||
           mode == VP_FLIGHT_MODE_POS_HOLD ||
           mode == VP_FLIGHT_MODE_AUTO_MISSION ||
           mode == VP_FLIGHT_MODE_RTL || mode == VP_FLIGHT_MODE_LAND;
}

static void suppress_motor_output(
    vp_autonomous_control_binding_output_t *output)
{
    uint32_t motor;
    output->motor_command_valid = false;
    output->mixer.actuator_command.enabled = false;
    for (motor = 0U; motor < VP_MOTOR_COUNT; motor++) {
        output->mixer.actuator_command.motor_demand[motor] = 0.0f;
    }
}

vp_result_t vp_autonomous_control_binding_initialize(
    const vp_autonomous_control_binding_config_t *config,
    vp_autonomous_control_binding_t *out_binding)
{
    vp_autonomous_control_binding_t binding;
    vp_result_t result;

    if (config == NULL || out_binding == NULL ||
        !isfinite(config->minimum_dt_s) || config->minimum_dt_s <= 0.0f ||
        !isfinite(config->maximum_dt_s) ||
        config->maximum_dt_s < config->minimum_dt_s) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    memset(&binding, 0, sizeof(binding));
    binding.config = *config;
    result = vp_acceleration_to_attitude_binding_initialize(
        &config->acceleration_to_attitude, &binding.acceleration_to_attitude);
    if (result != VP_RESULT_OK) return result;
    result = vp_attitude_controller_initialize(&config->attitude_controller,
                                               &binding.attitude_controller);
    if (result != VP_RESULT_OK) return result;
    result = vp_rate_controller_initialize(&config->rate_controller,
                                           &binding.rate_controller);
    if (result != VP_RESULT_OK) return result;
    result = vp_attitude_controller_set_enabled(&binding.attitude_controller,
                                                true);
    if (result != VP_RESULT_OK) return result;
    result = vp_rate_controller_set_enabled(&binding.rate_controller, true);
    if (result != VP_RESULT_OK) return result;

    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_autonomous_control_binding_reset(
    vp_autonomous_control_binding_t *binding)
{
    vp_attitude_controller_t attitude_candidate;
    vp_rate_controller_t rate_candidate;
    vp_result_t result;

    if (binding == NULL) return VP_RESULT_INVALID_ARGUMENT;
    attitude_candidate = binding->attitude_controller;
    rate_candidate = binding->rate_controller;
    result = vp_attitude_controller_reset(&attitude_candidate);
    if (result != VP_RESULT_OK) return result;
    result = vp_rate_controller_reset(&rate_candidate);
    if (result != VP_RESULT_OK) return result;
    binding->attitude_controller = attitude_candidate;
    binding->rate_controller = rate_candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_autonomous_control_binding_step(
    vp_autonomous_control_binding_t *binding,
    const vp_motor_mixer_t *mixer,
    const vp_autonomous_control_binding_input_t *input,
    vp_autonomous_control_binding_output_t *out_output)
{
    vp_autonomous_control_binding_output_t output = {0};
    vp_attitude_controller_t attitude_candidate;
    vp_rate_controller_t rate_candidate;
    vp_result_t result;

    if (binding == NULL || mixer == NULL || input == NULL ||
        out_output == NULL || input->mode == NULL ||
        (int32_t)input->mode->safety_state < 0 ||
        input->mode->safety_state > VP_VEHICLE_ARMED ||
        (int32_t)input->mode->flight_mode < 0 ||
        input->mode->flight_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    *out_output = output;
    attitude_candidate = binding->attitude_controller;
    rate_candidate = binding->rate_controller;
    if (input->mode->safety_state == VP_VEHICLE_DISARMED) {
        result = vp_attitude_controller_reset(&attitude_candidate);
        if (result != VP_RESULT_OK) return result;
        result = vp_rate_controller_reset(&rate_candidate);
        if (result != VP_RESULT_OK) return result;
        result = vp_motor_mixer_step(mixer, 0.0f,
                                     (vp_vec3f_t){0.0f, 0.0f, 0.0f}, false,
                                     &output.mixer);
        if (result == VP_RESULT_OK) {
            output.motor_command_valid = true;
            binding->attitude_controller = attitude_candidate;
            binding->rate_controller = rate_candidate;
            *out_output = output;
        }
        return result;
    }

    if (!autonomous_mode_valid(input->mode->flight_mode) ||
        !input->mode->mode_ready || !input->acceleration_valid ||
        !input->attitude_valid || !input->rate_valid) {
        *out_output = output;
        return VP_RESULT_NOT_READY;
    }
    if (!isfinite(input->dt_s) || input->dt_s < binding->config.minimum_dt_s ||
        input->dt_s > binding->config.maximum_dt_s ||
        !isfinite(input->measured_rate_body_frd_rad_s.x) ||
        !isfinite(input->measured_rate_body_frd_rad_s.y) ||
        !isfinite(input->measured_rate_body_frd_rad_s.z)) {
        return VP_RESULT_DATA_INVALID;
    }

    {
        vp_acceleration_to_attitude_input_t conversion_input;
        conversion_input.desired_acceleration_ned_m_s2 =
            input->desired_acceleration_ned_m_s2;
        conversion_input.desired_yaw_rad = input->desired_yaw_rad;
        result = vp_acceleration_to_attitude_binding_step(
            &binding->acceleration_to_attitude, &conversion_input,
            &output.acceleration_to_attitude);
    }
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_attitude_controller_step(
        &attitude_candidate,
        output.acceleration_to_attitude.desired_attitude_body_to_ned,
        input->estimated_attitude_body_to_ned, &output.attitude);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_rate_controller_step(
        &rate_candidate, output.attitude.desired_rate_body_frd_rad_s,
        input->measured_rate_body_frd_rad_s, input->dt_s, &output.rate);
    if (result != VP_RESULT_OK) {
        *out_output = output;
        return result;
    }
    result = vp_motor_mixer_step(
        mixer, output.acceleration_to_attitude.collective_thrust_normalized,
        output.rate.control_effort, true, &output.mixer);
    if (result != VP_RESULT_OK) {
        suppress_motor_output(&output);
        *out_output = output;
        return result;
    }
    result = vp_acceleration_to_attitude_binding_apply_mixer_feedback(
        &binding->acceleration_to_attitude,
        output.mixer.achieved_collective_thrust,
        &output.acceleration_to_attitude);
    if (result != VP_RESULT_OK) {
        suppress_motor_output(&output);
        *out_output = output;
        return result;
    }
    result = vp_rate_controller_apply_tracking_feedback(
        &rate_candidate, output.mixer.achieved_control_effort, input->dt_s);
    if (result != VP_RESULT_OK) {
        suppress_motor_output(&output);
        *out_output = output;
        return result;
    }

    output.motor_command_valid = true;
    binding->attitude_controller = attitude_candidate;
    binding->rate_controller = rate_candidate;
    *out_output = output;
    return VP_RESULT_OK;
}
