#include "flight_control_cycle_binding.h"

vp_result_t vp_flight_control_cycle_binding_step(
    vp_flight_control_dispatch_binding_t *control_binding,
    const vp_motor_mixer_t *mixer,
    vp_actuator_output_t *actuator_output,
    vp_failsafe_input_t *failsafe_input,
    const vp_flight_control_dispatch_input_t *input,
    vp_flight_control_cycle_output_t *out_output)
{
    vp_flight_control_cycle_output_t output = {0};
    vp_result_t result;

    if (out_output == NULL) {
        if (actuator_output != NULL) {
            result = vp_actuator_output_force_safe(actuator_output);
            if (result != VP_RESULT_OK) return result;
        }
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_output = output;
    if (actuator_output == NULL || failsafe_input == NULL) {
        output.control_result = VP_RESULT_INVALID_ARGUMENT;
        output.actuator_result = actuator_output != NULL
            ? vp_actuator_output_force_safe(actuator_output)
            : VP_RESULT_NOT_READY;
        *out_output = output;
        return output.actuator_result == VP_RESULT_OK
            ? output.control_result
            : output.actuator_result;
    }

    output.control_result = vp_flight_control_dispatch_binding_step(
        control_binding, mixer, input, &output.control);
    if (output.control_result == VP_RESULT_OK &&
        output.control.motor_command_valid && input != NULL &&
        input->mode != NULL) {
        output.actuator_result = vp_actuator_output_apply(
            actuator_output, input->mode->safety_state,
            output.control.kind == VP_FLIGHT_CONTROL_DISPATCH_STABILIZE
                ? &output.control.control.stabilize.mixer.actuator_command
                : &output.control.control.autonomous.mixer.actuator_command);
    } else {
        if (output.control_result == VP_RESULT_OK) {
            output.control_result = VP_RESULT_NOT_READY;
        }
        output.actuator_result =
            vp_actuator_output_force_safe(actuator_output);
    }

    if (output.actuator_result != VP_RESULT_OK) {
        failsafe_input->actuator_healthy = false;
    }
    if (input != NULL && input->mode != NULL &&
        input->mode->safety_state == VP_VEHICLE_ARMED &&
        (output.control_result != VP_RESULT_OK ||
         output.actuator_result != VP_RESULT_OK)) {
        failsafe_input->critical_control_failure = true;
        failsafe_input->controllers_healthy = false;
    }

    *out_output = output;
    return output.actuator_result == VP_RESULT_OK
        ? output.control_result
        : output.actuator_result;
}
