#include "flight_control_dispatch_binding.h"

#include <string.h>

static bool mode_status_valid(const vp_flight_mode_status_t *mode)
{
    return mode != NULL &&
           (int32_t)mode->safety_state >= (int32_t)VP_VEHICLE_DISARMED &&
           mode->safety_state <= VP_VEHICLE_ARMED &&
           (int32_t)mode->flight_mode >= (int32_t)VP_FLIGHT_MODE_STABILIZE &&
           mode->flight_mode < VP_FLIGHT_MODE_COUNT;
}

vp_result_t vp_flight_control_dispatch_binding_initialize(
    const vp_flight_control_dispatch_config_t *config,
    vp_flight_control_dispatch_binding_t *out_binding)
{
    vp_flight_control_dispatch_binding_t binding = {0};
    vp_result_t result;
    if (config == NULL || out_binding == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_stabilized_control_binding_initialize(
        &config->stabilize, &binding.stabilize);
    if (result != VP_RESULT_OK) return result;
    result = vp_autonomous_control_binding_initialize(
        &config->autonomous, &binding.autonomous);
    if (result != VP_RESULT_OK) return result;
    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_control_dispatch_binding_reset(
    vp_flight_control_dispatch_binding_t *binding)
{
    vp_flight_control_dispatch_binding_t candidate;
    vp_result_t result;
    if (binding == NULL) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *binding;
    result = vp_stabilized_control_binding_reset(&candidate.stabilize);
    if (result != VP_RESULT_OK) return result;
    result = vp_autonomous_control_binding_reset(&candidate.autonomous);
    if (result != VP_RESULT_OK) return result;
    candidate.mode_valid = false;
    *binding = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_control_dispatch_binding_step(
    vp_flight_control_dispatch_binding_t *binding,
    const vp_motor_mixer_t *mixer,
    const vp_flight_control_dispatch_input_t *input,
    vp_flight_control_dispatch_output_t *out_output)
{
    vp_flight_control_dispatch_output_t output = {0};
    vp_stabilized_control_binding_t stabilize_candidate;
    vp_autonomous_control_binding_t autonomous_candidate;
    bool mode_changed;
    vp_result_t result;

    if (out_output == NULL) return VP_RESULT_INVALID_ARGUMENT;
    *out_output = output;
    if (binding == NULL || mixer == NULL || input == NULL ||
        !mode_status_valid(input->mode)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    mode_changed = !binding->mode_valid ||
                   binding->last_mode != input->mode->flight_mode;
    stabilize_candidate = binding->stabilize;
    autonomous_candidate = binding->autonomous;
    if (mode_changed) {
        result = vp_stabilized_control_binding_reset(&stabilize_candidate);
        if (result != VP_RESULT_OK) return result;
        result = vp_autonomous_control_binding_reset(&autonomous_candidate);
        if (result != VP_RESULT_OK) return result;
    }

    if (input->mode->flight_mode == VP_FLIGHT_MODE_STABILIZE) {
        vp_stabilized_control_binding_input_t control_input = {0};
        vp_stabilized_control_binding_output_t control_output = {0};
        if (input->stabilize == NULL &&
            input->mode->safety_state != VP_VEHICLE_DISARMED) {
            result = VP_RESULT_NOT_READY;
        } else {
            if (input->stabilize != NULL) {
                control_input = *input->stabilize;
            }
            control_input.mode = input->mode;
            output.kind = VP_FLIGHT_CONTROL_DISPATCH_STABILIZE;
            result = vp_stabilized_control_binding_step(
                &stabilize_candidate, mixer, &control_input, &control_output);
            output.control.stabilize = control_output;
            output.motor_command_valid = control_output.motor_command_valid;
        }
    } else {
        vp_autonomous_control_binding_input_t control_input = {0};
        vp_autonomous_control_binding_output_t control_output = {0};
        if (input->autonomous == NULL &&
            input->mode->safety_state != VP_VEHICLE_DISARMED) {
            result = VP_RESULT_NOT_READY;
        } else {
            if (input->autonomous != NULL) {
                control_input = *input->autonomous;
            }
            control_input.mode = input->mode;
            output.kind = VP_FLIGHT_CONTROL_DISPATCH_AUTONOMOUS;
            result = vp_autonomous_control_binding_step(
                &autonomous_candidate, mixer, &control_input, &control_output);
            output.control.autonomous = control_output;
            output.motor_command_valid = control_output.motor_command_valid;
        }
    }

    if (result == VP_RESULT_OK || mode_changed) {
        binding->stabilize = stabilize_candidate;
        binding->autonomous = autonomous_candidate;
        binding->last_mode = input->mode->flight_mode;
        binding->mode_valid = true;
    }
    *out_output = output;
    return result;
}
