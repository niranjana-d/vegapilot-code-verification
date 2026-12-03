#include "failsafe_logging_binding.h"

#include <stddef.h>
#include <string.h>

static bool same_decision(const vp_failsafe_decision_t *a,
                          const vp_failsafe_decision_t *b)
{
    return a->action == b->action && a->priority == b->priority &&
        a->active_reasons == b->active_reasons &&
        a->selected_reason == b->selected_reason &&
        a->has_target_mode == b->has_target_mode &&
        (!a->has_target_mode || a->target_mode == b->target_mode) &&
        a->mission_abort_required == b->mission_abort_required &&
        a->disarm_required == b->disarm_required &&
        a->block_mode_commands == b->block_mode_commands &&
        a->critical_latched == b->critical_latched;
}

static void put_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

vp_result_t vp_failsafe_logging_binding_initialize(
    vp_failsafe_logging_binding_t *binding,
    vp_logging_t *logging)
{
    if (binding == NULL || logging == NULL || !logging->initialized)
        return VP_RESULT_INVALID_ARGUMENT;
    memset(binding, 0, sizeof(*binding));
    binding->logging = logging;
    return VP_RESULT_OK;
}

vp_result_t vp_failsafe_logging_binding_observe_cycle(
    vp_failsafe_logging_binding_t *binding,
    const vp_safety_cycle_output_t *cycle,
    uint64_t now_us)
{
    const vp_failsafe_decision_t *decision;
    vp_log_record_t record;
    uint8_t flags = 0U;
    vp_result_t result;

    if (binding == NULL || binding->logging == NULL || cycle == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    decision = &cycle->decision;
    if ((int32_t)decision->action < (int32_t)VP_FAILSAFE_ACTION_CONTINUE ||
        decision->action > VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE ||
        (int32_t)decision->priority < (int32_t)VP_FAILSAFE_PRIORITY_NONE ||
        decision->priority > VP_FAILSAFE_PRIORITY_NONCRITICAL ||
        (decision->has_target_mode &&
         (decision->target_mode < VP_FLIGHT_MODE_STABILIZE ||
          decision->target_mode >= VP_FLIGHT_MODE_COUNT))) {
        return VP_RESULT_DATA_INVALID;
    }
    if (binding->timestamp_valid && now_us < binding->last_timestamp_us)
        return VP_RESULT_INVALID_ARGUMENT;
    if (binding->has_last_decision &&
        same_decision(&binding->last_decision, decision)) {
        return VP_RESULT_NOT_READY;
    }

    memset(&record, 0, sizeof(record));
    record.timestamp_us = now_us;
    record.event_id = VP_FAILSAFE_LOG_EVENT_ID;
    record.type = VP_LOG_RECORD_EVENT;
    record.priority = VP_LOG_PRIORITY_SAFETY;
    record.payload_length = VP_FAILSAFE_LOG_PAYLOAD_LENGTH;
    record.payload[0] = VP_FAILSAFE_LOG_SCHEMA_VERSION;
    record.payload[1] = (uint8_t)decision->action;
    record.payload[2] = (uint8_t)decision->priority;
    if (decision->has_target_mode) flags |= 1U << 0;
    if (decision->mission_abort_required) flags |= 1U << 1;
    if (decision->disarm_required) flags |= 1U << 2;
    if (decision->block_mode_commands) flags |= 1U << 3;
    if (decision->critical_latched) flags |= 1U << 4;
    record.payload[3] = flags;
    record.payload[4] = decision->has_target_mode
        ? (uint8_t)decision->target_mode : 0xFFU;
    put_u32_le(&record.payload[5], decision->selected_reason);
    put_u32_le(&record.payload[9], decision->active_reasons);

    result = vp_logging_emit(binding->logging, &record);
    if (result != VP_RESULT_OK) return result;
    binding->last_decision = *decision;
    binding->has_last_decision = true;
    binding->last_timestamp_us = now_us;
    binding->timestamp_valid = true;
    return VP_RESULT_OK;
}
