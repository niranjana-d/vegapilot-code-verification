#include "actuator_output.h"

#include "../math/math_utils.h"

static vp_result_t reassert_safe(vp_actuator_output_t *output,
                                 const vp_result_t primary_result,
                                 const bool latch_fault)
{
    const vp_result_t safe_result =
        output->actuator.force_safe(output->actuator.context);
    output->last_apply_result = primary_result;
    output->last_safe_result = safe_result;
    if (latch_fault || safe_result != VP_RESULT_OK) {
        output->state = VP_ACTUATOR_OUTPUT_FAULT;
    } else {
        output->state = VP_ACTUATOR_OUTPUT_SAFE;
    }
    return safe_result == VP_RESULT_OK ? primary_result : safe_result;
}

static bool command_valid(const vp_actuator_command_t *command)
{
    uint32_t motor;
    for (motor = 0U; motor < VP_MOTOR_COUNT; ++motor) {
        if (!vp_math_f32_is_finite(command->motor_demand[motor]) ||
            command->motor_demand[motor] < 0.0f ||
            command->motor_demand[motor] > 1.0f) {
            return false;
        }
    }
    return true;
}

vp_result_t vp_actuator_output_initialize(
    const vp_actuator_interface_t *actuator,
    vp_actuator_output_t *out_output)
{
    vp_actuator_output_t candidate = {0};
    vp_result_t result;

    if (actuator == 0 || out_output == 0 || actuator->initialize == 0 ||
        actuator->write == 0 || actuator->force_safe == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (out_output->initialized) return VP_RESULT_NOT_READY;

    candidate.actuator = *actuator;
    candidate.initialized = true;
    candidate.state = VP_ACTUATOR_OUTPUT_UNINITIALIZED;
    candidate.last_apply_result = VP_RESULT_NOT_READY;
    candidate.last_safe_result = VP_RESULT_NOT_READY;
    result = candidate.actuator.initialize(candidate.actuator.context);
    if (result != VP_RESULT_OK) {
        candidate.state = VP_ACTUATOR_OUTPUT_FAULT;
        result = reassert_safe(&candidate, result, true);
        *out_output = candidate;
        return result;
    }

    result = candidate.actuator.force_safe(candidate.actuator.context);
    candidate.last_safe_result = result;
    candidate.last_apply_result = result;
    candidate.state = result == VP_RESULT_OK
                          ? VP_ACTUATOR_OUTPUT_SAFE
                          : VP_ACTUATOR_OUTPUT_FAULT;
    *out_output = candidate;
    return result;
}

vp_result_t vp_actuator_output_recover(
    vp_actuator_output_t *output,
    const vp_altitude_mode_runtime_t *runtime)
{
    vp_actuator_output_t candidate = {0};
    vp_result_t result;

    if (output == 0 || runtime == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (!output->initialized || output->state != VP_ACTUATOR_OUTPUT_FAULT ||
        !runtime->altitude_setpoint.initialized ||
        runtime->modes.flight_mode < VP_FLIGHT_MODE_STABILIZE ||
        runtime->modes.flight_mode >= VP_FLIGHT_MODE_COUNT ||
        runtime->modes.safety_state != VP_VEHICLE_DISARMED) {
        return VP_RESULT_NOT_READY;
    }

    candidate.actuator = output->actuator;
    candidate.initialized = true;
    candidate.state = VP_ACTUATOR_OUTPUT_UNINITIALIZED;
    candidate.last_apply_result = VP_RESULT_NOT_READY;
    candidate.last_safe_result = VP_RESULT_NOT_READY;
    result = candidate.actuator.initialize(candidate.actuator.context);
    if (result != VP_RESULT_OK) {
        candidate.state = VP_ACTUATOR_OUTPUT_FAULT;
        result = reassert_safe(&candidate, result, true);
        *output = candidate;
        return result;
    }

    result = candidate.actuator.force_safe(candidate.actuator.context);
    candidate.last_safe_result = result;
    candidate.last_apply_result = result;
    candidate.state = result == VP_RESULT_OK
                          ? VP_ACTUATOR_OUTPUT_SAFE
                          : VP_ACTUATOR_OUTPUT_FAULT;
    *output = candidate;
    return result;
}

vp_result_t vp_actuator_output_apply(
    vp_actuator_output_t *output,
    const vp_vehicle_safety_state_t safety_state,
    const vp_actuator_command_t *command)
{
    vp_result_t result;

    if (output == 0 || command == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (!output->initialized) return VP_RESULT_NOT_READY;
    if (output->state == VP_ACTUATOR_OUTPUT_FAULT) {
        result = reassert_safe(output, VP_RESULT_NOT_READY, true);
        return result == VP_RESULT_OK ? VP_RESULT_NOT_READY : result;
    }
    if (output->state != VP_ACTUATOR_OUTPUT_SAFE &&
        output->state != VP_ACTUATOR_OUTPUT_ACTIVE) {
        return reassert_safe(output, VP_RESULT_DATA_INVALID, true);
    }
    if (safety_state != VP_VEHICLE_DISARMED &&
        safety_state != VP_VEHICLE_ARMED) {
        return reassert_safe(output, VP_RESULT_INVALID_ARGUMENT, true);
    }
    if (safety_state == VP_VEHICLE_DISARMED || !command->enabled) {
        result = output->actuator.force_safe(output->actuator.context);
        output->last_apply_result = result;
        output->last_safe_result = result;
        output->state = result == VP_RESULT_OK
                            ? VP_ACTUATOR_OUTPUT_SAFE
                            : VP_ACTUATOR_OUTPUT_FAULT;
        return result;
    }
    if (!command_valid(command)) {
        return reassert_safe(output, VP_RESULT_DATA_INVALID, true);
    }

    result = output->actuator.write(output->actuator.context, command);
    output->last_apply_result = result;
    if (result == VP_RESULT_OK) {
        output->state = VP_ACTUATOR_OUTPUT_ACTIVE;
        return VP_RESULT_OK;
    }
    return reassert_safe(output, result, true);
}

vp_result_t vp_actuator_output_force_safe(vp_actuator_output_t *output)
{
    vp_result_t result;
    const bool was_faulted = output != 0 &&
                             output->state == VP_ACTUATOR_OUTPUT_FAULT;

    if (output == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (!output->initialized) return VP_RESULT_NOT_READY;
    result = output->actuator.force_safe(output->actuator.context);
    output->last_safe_result = result;
    output->last_apply_result = result;
    output->state = result == VP_RESULT_OK && !was_faulted
                        ? VP_ACTUATOR_OUTPUT_SAFE
                        : VP_ACTUATOR_OUTPUT_FAULT;
    return result;
}

vp_result_t vp_actuator_output_handle_failsafe_event(
    vp_actuator_output_t *output,
    const vp_failsafe_action_event_t *event)
{
    if (output == 0 || event == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (!event->actuator_disarm_required && !event->arm_inhibit_required)
        return VP_RESULT_OK;
    return vp_actuator_output_force_safe(output);
}
