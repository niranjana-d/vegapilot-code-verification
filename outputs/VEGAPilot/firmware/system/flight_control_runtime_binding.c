#include "flight_control_runtime_binding.h"

static vp_result_t tracking_feedback_preflight(
    const vp_autonomous_setpoint_binding_t *binding,
    const vp_autonomous_setpoint_binding_input_t *input)
{
    vp_autonomous_setpoint_binding_t binding_candidate;
    vp_autonomous_setpoint_binding_input_t input_candidate;
    vp_altitude_mode_runtime_t altitude_runtime_candidate;
    vp_position_hold_binding_t position_hold_candidate;
    vp_velocity_controller_t mission_velocity_candidate;
    vp_altitude_controller_t landing_altitude_candidate;

    if (binding == NULL || input == NULL) return VP_RESULT_INVALID_ARGUMENT;
    binding_candidate = *binding;
    input_candidate = *input;
    if (input->altitude_runtime != NULL) {
        altitude_runtime_candidate = *input->altitude_runtime;
        input_candidate.altitude_runtime = &altitude_runtime_candidate;
    }
    if (input->position_hold_state != NULL) {
        position_hold_candidate = *input->position_hold_state;
        input_candidate.position_hold_state = &position_hold_candidate;
    }
    if (input->mission_velocity_controller != NULL) {
        mission_velocity_candidate = *input->mission_velocity_controller;
        input_candidate.mission_velocity_controller =
            &mission_velocity_candidate;
    }
    if (input->landing_altitude_controller != NULL) {
        landing_altitude_candidate = *input->landing_altitude_controller;
        input_candidate.landing_altitude_controller =
            &landing_altitude_candidate;
    }

    /* Probe the exact tracking path on copies so missing, disabled, held, or
     * otherwise unusable controller state is rejected before motor output. */
    return vp_autonomous_setpoint_binding_apply_tracking_feedback(
        &binding_candidate, &input_candidate, (vp_vec3f_t){0.0f, 0.0f, 0.0f});
}

static void record_cycle_failure(vp_failsafe_input_t *failsafe_input,
                                 const vp_flight_mode_status_t *mode,
                                 vp_result_t control_result,
                                 vp_result_t actuator_result)
{
    if (failsafe_input == NULL) return;
    if (actuator_result != VP_RESULT_OK) {
        failsafe_input->actuator_healthy = false;
    }
    if (mode != NULL && mode->safety_state == VP_VEHICLE_ARMED &&
        (control_result != VP_RESULT_OK || actuator_result != VP_RESULT_OK)) {
        failsafe_input->critical_control_failure = true;
        failsafe_input->controllers_healthy = false;
    }
}

vp_result_t vp_flight_control_runtime_binding_initialize(
    const vp_flight_control_runtime_binding_config_t *config,
    vp_flight_control_runtime_binding_t *out_binding)
{
    vp_flight_control_runtime_binding_t binding = {0};
    vp_result_t result;
    if (config == NULL || out_binding == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_autonomous_setpoint_binding_initialize(
        &config->autonomous_setpoint, &binding.autonomous_setpoint);
    if (result != VP_RESULT_OK) return result;
    result = vp_flight_control_dispatch_binding_initialize(
        &config->control_dispatch, &binding.control_dispatch);
    if (result != VP_RESULT_OK) return result;
    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_control_runtime_binding_reset(
    vp_flight_control_runtime_binding_t *binding)
{
    vp_flight_control_runtime_binding_t candidate;
    vp_result_t result;
    if (binding == NULL) return VP_RESULT_INVALID_ARGUMENT;
    candidate = *binding;
    result = vp_autonomous_setpoint_binding_reset(
        &candidate.autonomous_setpoint);
    if (result != VP_RESULT_OK) return result;
    result = vp_flight_control_dispatch_binding_reset(
        &candidate.control_dispatch);
    if (result != VP_RESULT_OK) return result;
    *binding = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_control_runtime_binding_step(
    vp_flight_control_runtime_binding_t *binding,
    const vp_flight_control_runtime_input_t *input,
    vp_flight_control_runtime_output_t *out_output)
{
    vp_flight_control_runtime_output_t output = {0};
    vp_flight_control_dispatch_input_t dispatch_input = {0};
    vp_autonomous_setpoint_binding_input_t setpoint_input;
    vp_autonomous_control_binding_input_t autonomous_control_input;
    bool autonomous_setpoint_required;
    vp_result_t result;

    if (out_output == NULL) {
        vp_result_t safe_result = VP_RESULT_NOT_READY;
        if (input != NULL && input->actuator_output != NULL) {
            safe_result = vp_actuator_output_force_safe(input->actuator_output);
        }
        record_cycle_failure(
            input != NULL ? input->failsafe_input : NULL,
            input != NULL ? input->mode : NULL,
            VP_RESULT_INVALID_ARGUMENT, safe_result);
        if (safe_result != VP_RESULT_OK && input != NULL &&
            input->actuator_output != NULL) return safe_result;
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_output = output;
    if (binding == NULL || input == NULL) {
        output.autonomous_setpoint_result = VP_RESULT_INVALID_ARGUMENT;
        output.cycle.control_result = VP_RESULT_INVALID_ARGUMENT;
        output.cycle.actuator_result = input != NULL &&
                                       input->actuator_output != NULL
            ? vp_actuator_output_force_safe(input->actuator_output)
            : VP_RESULT_NOT_READY;
        record_cycle_failure(
            input != NULL ? input->failsafe_input : NULL,
            input != NULL ? input->mode : NULL,
            output.cycle.control_result,
            output.cycle.actuator_result);
        *out_output = output;
        return output.cycle.actuator_result == VP_RESULT_OK
            ? output.cycle.control_result
            : output.cycle.actuator_result;
    }

    dispatch_input.mode = input->mode;
    dispatch_input.stabilize = input->stabilized;
    autonomous_setpoint_required = input->mode != NULL &&
        input->mode->safety_state == VP_VEHICLE_ARMED &&
        input->mode->flight_mode != VP_FLIGHT_MODE_STABILIZE;

    if (autonomous_setpoint_required) {
        output.autonomous_setpoint_attempted = true;
        if (input->autonomous_setpoint == NULL) {
            output.autonomous_setpoint_result = VP_RESULT_NOT_READY;
        } else {
            setpoint_input = *input->autonomous_setpoint;
            setpoint_input.mode = input->mode;
            output.autonomous_setpoint_result =
                vp_autonomous_setpoint_binding_step(
                    &binding->autonomous_setpoint, &setpoint_input,
                    &autonomous_control_input);
            if (output.autonomous_setpoint_result == VP_RESULT_OK) {
                output.tracking_feedback_preflight_attempted = true;
                output.tracking_feedback_preflight_result =
                    tracking_feedback_preflight(
                        &binding->autonomous_setpoint, &setpoint_input);
                if (output.tracking_feedback_preflight_result == VP_RESULT_OK) {
                    dispatch_input.autonomous = &autonomous_control_input;
                } else {
                    vp_result_t reset_result =
                        vp_autonomous_setpoint_binding_reset(
                            &binding->autonomous_setpoint);
                    if (reset_result != VP_RESULT_OK) {
                        output.tracking_feedback_preflight_result =
                            reset_result;
                    }
                }
            }
        }
    } else {
        output.autonomous_setpoint_result = VP_RESULT_NOT_READY;
    }

    result = vp_flight_control_cycle_binding_step(
        &binding->control_dispatch, input->mixer, input->actuator_output,
        input->failsafe_input, &dispatch_input, &output.cycle);

    if (autonomous_setpoint_required &&
        output.autonomous_setpoint_result == VP_RESULT_OK &&
        result == VP_RESULT_OK && output.cycle.control.motor_command_valid) {
        const vp_vec3f_t achieved_acceleration = output.cycle.control.control
            .autonomous.acceleration_to_attitude
            .achieved_acceleration_ned_m_s2;
        output.tracking_feedback_attempted = true;
        output.tracking_feedback_result =
            vp_autonomous_setpoint_binding_apply_tracking_feedback(
                &binding->autonomous_setpoint, &setpoint_input,
                achieved_acceleration);
        if (output.tracking_feedback_result != VP_RESULT_OK) {
            vp_result_t safe_result =
                vp_actuator_output_force_safe(input->actuator_output);
            if (input->failsafe_input != NULL) {
                input->failsafe_input->critical_control_failure = true;
                input->failsafe_input->controllers_healthy = false;
                if (safe_result != VP_RESULT_OK) {
                    input->failsafe_input->actuator_healthy = false;
                }
            }
            output.cycle.actuator_result = safe_result;
            if (safe_result != VP_RESULT_OK) {
                output.cycle.control_result =
                    output.tracking_feedback_result;
            }
        }
    }

    *out_output = output;
    if (output.cycle.actuator_result != VP_RESULT_OK) {
        return output.cycle.actuator_result;
    }
    if (output.tracking_feedback_attempted &&
        output.tracking_feedback_result != VP_RESULT_OK) {
        return output.tracking_feedback_result;
    }
    if (output.tracking_feedback_preflight_attempted &&
        output.tracking_feedback_preflight_result != VP_RESULT_OK) {
        return output.tracking_feedback_preflight_result;
    }
    if (autonomous_setpoint_required &&
        output.autonomous_setpoint_result != VP_RESULT_OK) {
        return output.autonomous_setpoint_result;
    }
    return result;
}
