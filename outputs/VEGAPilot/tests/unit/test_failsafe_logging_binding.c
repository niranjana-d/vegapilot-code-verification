#include <assert.h>
#include <string.h>

#include "../../firmware/system/failsafe_logging_binding.h"

typedef struct {
    bool locked;
    uint32_t writes;
} fake_log_sink_t;

static bool try_lock(void *context)
{
    fake_log_sink_t *sink = (fake_log_sink_t *)context;
    if (sink->locked) return false;
    sink->locked = true;
    return true;
}

static void unlock(void *context)
{
    ((fake_log_sink_t *)context)->locked = false;
}

static vp_result_t write_record(void *context, const vp_log_record_t *record)
{
    (void)record;
    ((fake_log_sink_t *)context)->writes++;
    return VP_RESULT_OK;
}

int main(void)
{
    fake_log_sink_t sink_state = {false, 0U};
    const vp_logging_config_t config = {2U, &sink_state, try_lock, unlock};
    const vp_logging_sink_t sink = {&sink_state, write_record};
    vp_logging_t logging;
    vp_failsafe_logging_binding_t binding;
    vp_safety_cycle_output_t cycle;
    const vp_log_record_t *record;

    memset(&cycle, 0, sizeof(cycle));
    assert(vp_logging_initialize(&logging, &config, &sink) == VP_RESULT_OK);
    assert(vp_failsafe_logging_binding_initialize(&binding, &logging) ==
           VP_RESULT_OK);
    cycle.decision.action = VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE;
    cycle.decision.priority = VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL;
    cycle.decision.selected_reason = VP_FAILSAFE_REASON_CRITICAL_CONTROL;
    cycle.decision.active_reasons = VP_FAILSAFE_REASON_CRITICAL_CONTROL;
    cycle.decision.critical_latched = true;
    assert(vp_failsafe_logging_binding_observe_cycle(&binding, &cycle, 100U) ==
           VP_RESULT_OK);
    assert(logging.count == 1U);
    record = &logging.queue[0];
    assert(record->event_id == VP_FAILSAFE_LOG_EVENT_ID &&
           record->type == VP_LOG_RECORD_EVENT &&
           record->priority == VP_LOG_PRIORITY_SAFETY &&
           record->payload_length == VP_FAILSAFE_LOG_PAYLOAD_LENGTH);
    assert(record->payload[0] == VP_FAILSAFE_LOG_SCHEMA_VERSION &&
           record->payload[1] == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE &&
           record->payload[2] == VP_FAILSAFE_PRIORITY_CRITICAL_CONTROL &&
           record->payload[3] == (1U << 4) && record->payload[4] == 0xFFU);
    assert(record->payload[5] == VP_FAILSAFE_REASON_CRITICAL_CONTROL &&
           record->payload[9] == VP_FAILSAFE_REASON_CRITICAL_CONTROL);
    assert(vp_failsafe_logging_binding_observe_cycle(&binding, &cycle, 101U) ==
           VP_RESULT_NOT_READY);

    cycle.decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
    cycle.decision.priority = VP_FAILSAFE_PRIORITY_COMMUNICATION;
    cycle.decision.selected_reason = VP_FAILSAFE_REASON_COMMUNICATION;
    cycle.decision.active_reasons = VP_FAILSAFE_REASON_COMMUNICATION;
    cycle.decision.critical_latched = false;
    assert(vp_failsafe_logging_binding_observe_cycle(&binding, &cycle, 102U) ==
           VP_RESULT_OK);
    cycle.decision.selected_reason = VP_FAILSAFE_REASON_RECEIVER;
    cycle.decision.active_reasons = VP_FAILSAFE_REASON_RECEIVER;
    assert(vp_failsafe_logging_binding_observe_cycle(&binding, &cycle, 103U) ==
           VP_RESULT_NOT_READY);
    assert(binding.last_decision.selected_reason ==
           VP_FAILSAFE_REASON_COMMUNICATION);
    assert(vp_logging_drain_one(&logging) == VP_RESULT_OK);
    assert(vp_failsafe_logging_binding_observe_cycle(&binding, &cycle, 104U) ==
           VP_RESULT_OK);
    assert(vp_failsafe_logging_binding_observe_cycle(&binding, &cycle, 103U) ==
           VP_RESULT_INVALID_ARGUMENT);
    return 0;
}
