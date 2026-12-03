#include "mavlink_flight_command_binding.h"

#include <math.h>

static vp_mavlink_command_result_t map_result(vp_result_t result)
{
    switch (result) {
    case VP_RESULT_OK: return VP_MAV_RESULT_ACCEPTED;
    case VP_RESULT_NOT_READY: return VP_MAV_RESULT_TEMPORARILY_REJECTED;
    case VP_RESULT_UNSUPPORTED: return VP_MAV_RESULT_UNSUPPORTED;
    case VP_RESULT_IO_ERROR: return VP_MAV_RESULT_FAILED;
    case VP_RESULT_INVALID_ARGUMENT:
    case VP_RESULT_DATA_INVALID:
    default: return VP_MAV_RESULT_DENIED;
    }
}

static bool binding_valid(const vp_mavlink_flight_command_binding_t *binding)
{
    uint8_t index;
    uint8_t other;
    if (binding == 0 || binding->runtime == 0 ||
        binding->actuator_output == 0 || binding->readiness == 0 ||
        binding->failsafe_event == 0 || binding->mode_map == 0 ||
        binding->mode_map_count == 0U ||
        binding->mode_map_count > VP_MAVLINK_FLIGHT_MODE_MAP_CAPACITY ||
        binding->authorize_disarm == 0 ||
        !isfinite(binding->current_altitude_m)) {
        return false;
    }
    for (index = 0U; index < binding->mode_map_count; ++index) {
        if ((int32_t)binding->mode_map[index].flight_mode <
                (int32_t)VP_FLIGHT_MODE_STABILIZE ||
            binding->mode_map[index].flight_mode >= VP_FLIGHT_MODE_COUNT ||
            binding->mode_map[index].custom_mode_id >
                VP_MAVLINK_CUSTOM_MODE_MAX_EXACT_FLOAT_INTEGER) {
            return false;
        }
        for (other = (uint8_t)(index + 1U);
             other < binding->mode_map_count; ++other) {
            if (binding->mode_map[index].custom_mode_id ==
                binding->mode_map[other].custom_mode_id) {
                return false;
            }
        }
    }
    return true;
}

static const vp_mavlink_flight_mode_map_entry_t *find_mode(
    const vp_mavlink_flight_command_binding_t *binding,
    float custom_mode_value)
{
    uint32_t custom_mode_id;
    uint8_t index;
    if (!isfinite(custom_mode_value) || custom_mode_value < 0.0f ||
        floorf(custom_mode_value) != custom_mode_value ||
        (double)custom_mode_value > (double)UINT32_MAX) {
        return 0;
    }
    custom_mode_id = (uint32_t)custom_mode_value;
    for (index = 0U; index < binding->mode_map_count; ++index) {
        if (binding->mode_map[index].custom_mode_id == custom_mode_id) {
            return &binding->mode_map[index];
        }
    }
    return 0;
}

static vp_mavlink_command_result_t execute_set_mode(
    vp_mavlink_flight_command_binding_t *binding,
    const vp_mavlink_command_long_t *command)
{
    const vp_mavlink_flight_mode_map_entry_t *entry;
    vp_altitude_mode_runtime_t candidate;
    vp_flight_mode_transition_t transition;
    vp_result_t result;

    if (command->integer_frame || command->parameters[0] !=
            (float)VP_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) {
        return VP_MAV_RESULT_UNSUPPORTED;
    }
    entry = find_mode(binding, command->parameters[1]);
    if (entry == 0) return VP_MAV_RESULT_UNSUPPORTED;

    candidate = *binding->runtime;
    result = vp_failsafe_apply_external_mode_command(
        binding->failsafe_event, &candidate, entry->flight_mode,
        binding->readiness, binding->current_altitude_m, &transition);
    if (result != VP_RESULT_OK) return map_result(result);
    *binding->runtime = candidate;
    return VP_MAV_RESULT_ACCEPTED;
}

static vp_mavlink_command_result_t execute_arm_disarm(
    vp_mavlink_flight_command_binding_t *binding,
    const vp_mavlink_command_long_t *command)
{
    vp_altitude_mode_runtime_t candidate;
    uint32_t failure_reasons = 0U;
    vp_result_t result;

    if (command->parameters[0] == 1.0f) {
        if (command->parameters[1] != 0.0f) return VP_MAV_RESULT_DENIED;
        candidate = *binding->runtime;
        result = vp_failsafe_apply_external_arm_command(
            binding->failsafe_event, &candidate, binding->readiness,
            binding->current_altitude_m, &failure_reasons);
        if (result != VP_RESULT_OK) return map_result(result);
        *binding->runtime = candidate;
        return VP_MAV_RESULT_ACCEPTED;
    }
    if (command->parameters[0] != 0.0f || command->parameters[1] != 0.0f) {
        return VP_MAV_RESULT_DENIED;
    }
    result = binding->authorize_disarm(binding->authorization_context, command);
    if (result != VP_RESULT_OK) return map_result(result);

    /* The physical safe-output callback must succeed before logical disarm. */
    result = vp_actuator_output_force_safe(binding->actuator_output);
    if (result != VP_RESULT_OK) return map_result(result);
    candidate = *binding->runtime;
    result = vp_altitude_mode_runtime_disarm(&candidate);
    if (result != VP_RESULT_OK) return map_result(result);
    *binding->runtime = candidate;
    return VP_MAV_RESULT_ACCEPTED;
}

vp_mavlink_command_result_t vp_mavlink_flight_command_execute(
    void *context,
    const vp_mavlink_command_long_t *command)
{
    vp_mavlink_flight_command_binding_t *binding =
        (vp_mavlink_flight_command_binding_t *)context;
    if (!binding_valid(binding) || command == 0) {
        return VP_MAV_RESULT_DENIED;
    }
    if (command->command == VP_MAV_CMD_DO_SET_MODE) {
        return execute_set_mode(binding, command);
    }
    if (command->command == VP_MAV_CMD_COMPONENT_ARM_DISARM) {
        return execute_arm_disarm(binding, command);
    }
    return VP_MAV_RESULT_UNSUPPORTED;
}
