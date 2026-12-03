#include "scheduler_diagnostics_binding.h"

#include <string.h>

static int task_index(const vp_scheduler_diagnostics_binding_t *binding,
                      uint16_t task_id)
{
    uint8_t i;
    for (i = 0U; i < binding->task_count; i++) {
        if (binding->task_ids[i] == task_id) return (int)i;
    }
    return -1;
}

static bool timing_healthy(
    const vp_scheduler_diagnostics_binding_t *binding)
{
    uint8_t i;
    if (binding->critical_timing_latched) return false;
    for (i = 0U; i < binding->task_count; i++) {
        if (binding->degraded[i]) return false;
    }
    return true;
}

static void write_u16(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
}

static void write_u32(uint8_t *bytes, uint32_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
    bytes[2] = (uint8_t)(value >> 16);
    bytes[3] = (uint8_t)(value >> 24);
}

static vp_result_t log_overrun(vp_logging_t *logging,
                               const vp_scheduler_timing_report_t *report,
                               vp_scheduler_criticality_t criticality,
                               vp_time_us_t timestamp_us)
{
    vp_log_record_t record = {0};
    if (logging == NULL) return VP_RESULT_NOT_READY;
    record.timestamp_us = timestamp_us;
    record.event_id = VP_SCHEDULER_TIMING_LOG_EVENT_ID;
    record.type = VP_LOG_RECORD_TIMING_DIAGNOSTIC;
    record.priority = report->overrun_level == VP_SCHEDULER_OVERRUN_SEVERE
        ? VP_LOG_PRIORITY_SAFETY
        : VP_LOG_PRIORITY_WARNING;
    record.payload_length = 16U;
    write_u16(&record.payload[0], report->task_id);
    record.payload[2] = (uint8_t)report->overrun_level;
    record.payload[3] = (uint8_t)criticality;
    write_u32(&record.payload[4], report->execution_time_us);
    write_u32(&record.payload[8], report->response_time_us);
    write_u32(&record.payload[12], report->overruns_in_window);
    return vp_logging_emit(logging, &record);
}

vp_result_t vp_scheduler_diagnostics_binding_initialize(
    const vp_scheduler_t *scheduler,
    const vp_scheduler_diagnostics_config_t *config,
    vp_scheduler_diagnostics_binding_t *out_binding)
{
    vp_scheduler_diagnostics_binding_t binding = {0};
    uint8_t i;
    if (scheduler == NULL || config == NULL || out_binding == NULL ||
        !scheduler->initialized || scheduler->task_count == 0U ||
        scheduler->task_count > VP_SCHEDULER_MAX_TASKS ||
        config->clean_completions_to_recover == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    binding.config = *config;
    binding.task_count = scheduler->task_count;
    for (i = 0U; i < scheduler->task_count; i++) {
        binding.task_ids[i] = scheduler->tasks[i].config.id;
    }
    *out_binding = binding;
    return VP_RESULT_OK;
}

vp_result_t vp_scheduler_diagnostics_binding_record_completion(
    vp_scheduler_diagnostics_binding_t *binding,
    vp_scheduler_t *scheduler,
    vp_logging_t *logging,
    uint16_t task_id,
    vp_time_us_t release_time_us,
    vp_time_us_t start_time_us,
    vp_time_us_t finish_time_us,
    vp_scheduler_diagnostics_output_t *out_output)
{
    vp_scheduler_diagnostics_output_t output = {0};
    vp_scheduler_criticality_t criticality = VP_SCHEDULER_TASK_NONCRITICAL;
    int index;
    vp_result_t result;

    if (binding == NULL || scheduler == NULL || out_output == NULL ||
        !scheduler->initialized || scheduler->task_count == 0U ||
        scheduler->task_count > VP_SCHEDULER_MAX_TASKS ||
        binding->task_count == 0U ||
        binding->task_count > VP_SCHEDULER_MAX_TASKS ||
        scheduler->task_count != binding->task_count) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    index = task_index(binding, task_id);
    if (index < 0) return VP_RESULT_INVALID_ARGUMENT;
    {
        uint8_t i;
        bool found = false;
        for (i = 0U; i < scheduler->task_count; i++) {
            if (scheduler->tasks[i].config.id == task_id) {
                criticality = scheduler->tasks[i].config.criticality;
                found = true;
                break;
            }
        }
        if (!found) return VP_RESULT_INVALID_ARGUMENT;
    }

    result = vp_scheduler_record_completion(scheduler, task_id,
        release_time_us, start_time_us, finish_time_us, &output.timing);
    if (result != VP_RESULT_OK) return result;

    if (criticality == VP_SCHEDULER_TASK_FLIGHT_CRITICAL) {
        if (output.timing.overrun) {
            binding->clean_streaks[index] = 0U;
            if (output.timing.overrun_level >= VP_SCHEDULER_OVERRUN_REPEATED) {
                binding->degraded[index] = true;
            }
            if (output.timing.overrun_level == VP_SCHEDULER_OVERRUN_SEVERE) {
                binding->critical_timing_latched = true;
            }
        } else if (binding->degraded[index]) {
            if (binding->clean_streaks[index] < UINT8_MAX) {
                binding->clean_streaks[index]++;
            }
            if (binding->clean_streaks[index] >=
                binding->config.clean_completions_to_recover) {
                binding->degraded[index] = false;
                binding->clean_streaks[index] = 0U;
            }
        }
    }

    output.logging_result = output.timing.overrun
        ? log_overrun(logging, &output.timing, criticality, finish_time_us)
        : VP_RESULT_OK;
    output.timing_healthy = timing_healthy(binding);
    output.critical_timing_latched = binding->critical_timing_latched;
    *out_output = output;
    return VP_RESULT_OK;
}

vp_result_t vp_scheduler_diagnostics_binding_apply(
    const vp_scheduler_diagnostics_binding_t *binding,
    vp_flight_readiness_t *readiness,
    vp_failsafe_input_t *failsafe_input)
{
    bool healthy;
    if (binding == NULL || readiness == NULL || failsafe_input == NULL ||
        binding->task_count == 0U ||
        binding->task_count > VP_SCHEDULER_MAX_TASKS) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    healthy = timing_healthy(binding);
    readiness->timing_healthy = readiness->timing_healthy && healthy;
    failsafe_input->flight.timing_healthy =
        failsafe_input->flight.timing_healthy && healthy;
    if (binding->critical_timing_latched) {
        failsafe_input->critical_control_failure = true;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_scheduler_diagnostics_binding_clear_latch(
    vp_scheduler_diagnostics_binding_t *binding,
    bool disarmed)
{
    uint8_t i;
    if (binding == NULL || binding->task_count == 0U ||
        binding->task_count > VP_SCHEDULER_MAX_TASKS) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!disarmed) return VP_RESULT_NOT_READY;
    for (i = 0U; i < binding->task_count; i++) {
        if (binding->degraded[i]) return VP_RESULT_NOT_READY;
    }
    binding->critical_timing_latched = false;
    return VP_RESULT_OK;
}
