#include "flight_control_safety_runtime_binding.h"

#include <math.h>

static void mark_control_fault(
    const vp_flight_control_safety_runtime_binding_input_t *input)
{
    if (input == NULL || input->control.failsafe_input == NULL) return;
    if (input->mode_runtime != NULL &&
        input->mode_runtime->modes.safety_state == VP_VEHICLE_ARMED) {
        input->control.failsafe_input->critical_control_failure = true;
        input->control.failsafe_input->controllers_healthy = false;
    }
}

vp_result_t vp_flight_control_safety_runtime_binding_initialize(
    const vp_flight_control_safety_runtime_binding_config_t *config,
    vp_flight_control_safety_runtime_binding_t *out_binding)
{
    vp_flight_control_safety_runtime_binding_t binding = {0};
    vp_result_t result;
    if (config == NULL || out_binding == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_flight_control_runtime_binding_initialize(
        &config->control, &binding.control);
    if (result != VP_RESULT_OK) return result;
    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_flight_control_safety_runtime_binding_step(
    vp_flight_control_safety_runtime_binding_t *binding,
    const vp_flight_control_safety_runtime_binding_input_t *input,
    vp_flight_control_safety_runtime_binding_output_t *out_output)
{
    vp_flight_control_safety_runtime_binding_output_t output = {0};
    vp_flight_control_runtime_input_t control_input;
    vp_result_t safe_result = VP_RESULT_NOT_READY;

    if (out_output == NULL) {
        bool safe_attempted = false;
        if (input != NULL && input->control.actuator_output != NULL) {
            safe_attempted = true;
            safe_result = vp_actuator_output_force_safe(
                input->control.actuator_output);
        }
        if (safe_attempted && safe_result != VP_RESULT_OK && input != NULL &&
            input->control.failsafe_input != NULL) {
            input->control.failsafe_input->actuator_healthy = false;
        }
        mark_control_fault(input);
        return safe_attempted && safe_result != VP_RESULT_OK
            ? safe_result
            : VP_RESULT_INVALID_ARGUMENT;
    }
    *out_output = output;
    if (binding == NULL || input == NULL || input->receiver_snapshot == NULL ||
        input->base_readiness == NULL || input->mode_runtime == NULL ||
        input->failsafe == NULL || input->mission == NULL ||
        input->control.failsafe_input == NULL ||
        input->control.actuator_output == NULL ||
        !isfinite(input->current_altitude_m)) {
        bool safe_attempted = false;
        if (input != NULL && input->control.actuator_output != NULL) {
            safe_attempted = true;
            safe_result = vp_actuator_output_force_safe(
                input->control.actuator_output);
        }
        if (safe_attempted && safe_result != VP_RESULT_OK && input != NULL &&
            input->control.failsafe_input != NULL) {
            input->control.failsafe_input->actuator_healthy = false;
        }
        mark_control_fault(input);
        output.control_status = VP_RESULT_INVALID_ARGUMENT;
        output.safety_status = VP_RESULT_INVALID_ARGUMENT;
        output.control.cycle.actuator_result = safe_result;
        *out_output = output;
        return safe_attempted && safe_result != VP_RESULT_OK
            ? safe_result
            : output.control_status;
    }

    output.safety_status = vp_safety_cycle_run_with_actions(
        input->receiver_snapshot, input->base_readiness,
        input->control.failsafe_input, input->mode_runtime, input->failsafe,
        input->mission, input->control.actuator_output,
        input->current_altitude_m, &output.safety);
    if (output.safety_status != VP_RESULT_OK ||
        output.safety.action_event.block_mode_commands ||
        output.safety.action_event.mode_transition_applied ||
        output.safety.mission_abort_applied) {
        output.control_skipped_for_safety = true;
        output.control_status = output.safety_status == VP_RESULT_OK
            ? VP_RESULT_NOT_READY
            : output.safety_status;
        safe_result = vp_actuator_output_force_safe(
            input->control.actuator_output);
        if (output.safety_status != VP_RESULT_OK) mark_control_fault(input);
        if (safe_result != VP_RESULT_OK) {
            input->control.failsafe_input->actuator_healthy = false;
            mark_control_fault(input);
            output.control.cycle.actuator_result = safe_result;
        }
    } else {
        control_input = input->control;
        control_input.mode = &input->mode_runtime->modes;
        output.control_status = vp_flight_control_runtime_binding_step(
            &binding->control, &control_input, &output.control);
        if (output.control_status != VP_RESULT_OK) {
            /* A failed controller tick is itself sufficient reason to stop
             * output. Do not depend on the policy reevaluation below to
             * request the safe state. */
            mark_control_fault(input);
            output.control_fault_safe_output_attempted = true;
            safe_result = vp_actuator_output_force_safe(
                control_input.actuator_output);
            output.control_fault_safe_output_status = safe_result;
            output.control.cycle.actuator_result = safe_result;
            if (safe_result != VP_RESULT_OK) {
                control_input.failsafe_input->actuator_healthy = false;
                mark_control_fault(input);
            }
            output.safety_rechecked_after_control_fault = true;
            output.safety_recheck_status = vp_safety_cycle_run_with_actions(
                input->receiver_snapshot, input->base_readiness,
                control_input.failsafe_input, input->mode_runtime,
                input->failsafe, input->mission,
                control_input.actuator_output, input->current_altitude_m,
                &output.safety);
            output.safety_status = output.safety_recheck_status;
            if (output.safety_status != VP_RESULT_OK ||
                output.safety.action_event.block_mode_commands ||
                output.safety.action_event.mode_transition_applied ||
                output.safety.mission_abort_applied) {
                safe_result = vp_actuator_output_force_safe(
                    control_input.actuator_output);
                if (output.safety_status != VP_RESULT_OK) {
                    mark_control_fault(input);
                }
                if (safe_result != VP_RESULT_OK) {
                    control_input.failsafe_input->actuator_healthy = false;
                    mark_control_fault(input);
                    output.control.cycle.actuator_result = safe_result;
                }
            }
        }
    }

    *out_output = output;
    if (output.control.cycle.actuator_result != VP_RESULT_OK) {
        return output.control.cycle.actuator_result;
    }
    if (output.safety_status != VP_RESULT_OK) {
        return output.safety_status;
    }
    return output.control_status;
}

vp_result_t vp_flight_control_safety_runtime_binding_recover(
    vp_flight_control_safety_runtime_binding_t *binding,
    vp_altitude_mode_runtime_t *mode_runtime,
    vp_actuator_output_t *actuator_output,
    vp_failsafe_t *failsafe,
    vp_failsafe_input_t *failsafe_input,
    const vp_failsafe_recovery_t *recovery)
{
    vp_result_t result;
    if (binding == NULL || mode_runtime == NULL || actuator_output == NULL ||
        failsafe == NULL || failsafe_input == NULL || recovery == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (mode_runtime->modes.safety_state != VP_VEHICLE_DISARMED ||
        !failsafe->critical_latched || !recovery->disarmed ||
        !recovery->sensors_healthy || !recovery->estimator_healthy ||
        !recovery->control_authority_healthy ||
        !recovery->safety_conditions_valid ||
        !recovery->no_critical_source_active) {
        return VP_RESULT_NOT_READY;
    }
    if (!actuator_output->initialized ||
        !mode_runtime->altitude_setpoint.initialized ||
        (int32_t)mode_runtime->modes.flight_mode <
            (int32_t)VP_FLIGHT_MODE_STABILIZE ||
        mode_runtime->modes.flight_mode >= VP_FLIGHT_MODE_COUNT) {
        return VP_RESULT_NOT_READY;
    }

    if (actuator_output->state == VP_ACTUATOR_OUTPUT_FAULT) {
        result = vp_actuator_output_recover(actuator_output, mode_runtime);
    } else if (actuator_output->state == VP_ACTUATOR_OUTPUT_SAFE ||
               actuator_output->state == VP_ACTUATOR_OUTPUT_ACTIVE) {
        result = vp_actuator_output_force_safe(actuator_output);
    } else {
        return VP_RESULT_NOT_READY;
    }
    if (result != VP_RESULT_OK) {
        failsafe_input->actuator_healthy = false;
        return result;
    }

    result = vp_flight_control_runtime_binding_reset(&binding->control);
    if (result != VP_RESULT_OK) {
        failsafe_input->controllers_healthy = false;
        failsafe_input->critical_control_failure = true;
        return result;
    }
    result = vp_failsafe_clear_critical(failsafe, recovery);
    if (result != VP_RESULT_OK) return result;
    failsafe_input->actuator_healthy = true;
    failsafe_input->controllers_healthy = recovery->control_authority_healthy;
    failsafe_input->critical_control_failure = false;
    return VP_RESULT_OK;
}
