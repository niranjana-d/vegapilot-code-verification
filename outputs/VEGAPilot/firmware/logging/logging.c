#include "logging.h"

#include <string.h>

static void vp_logging_count_drop(vp_logging_t *logging, uint8_t priority)
{
    if (priority < VP_LOG_PRIORITY_COUNT) {
        logging->dropped_by_priority[priority]++;
    }
}

static void vp_logging_remove_at(vp_logging_t *logging, uint8_t index)
{
    uint8_t remaining = (uint8_t)(logging->count - index - 1U);
    if (remaining > 0U) {
        memmove(&logging->queue[index], &logging->queue[index + 1U],
                (size_t)remaining * sizeof(logging->queue[0]));
    }
    logging->count--;
}

static void vp_logging_drop_below_safety(vp_logging_t *logging)
{
    uint8_t index = 0U;
    while (index < logging->count) {
        if (logging->queue[index].priority < VP_LOG_PRIORITY_SAFETY) {
            vp_logging_count_drop(logging, logging->queue[index].priority);
            vp_logging_remove_at(logging, index);
        } else {
            index++;
        }
    }
}

vp_result_t vp_logging_initialize(vp_logging_t *logging,
                                  const vp_logging_config_t *config,
                                  const vp_logging_sink_t *sink)
{
    if (logging == NULL || config == NULL || sink == NULL ||
        config->capacity == 0U || config->capacity > VP_LOGGING_MAX_RECORDS ||
        config->try_lock == NULL || config->unlock == NULL ||
        sink->write_record == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(logging, 0, sizeof(*logging));
    logging->config = *config;
    logging->sink = *sink;
    logging->initialized = true;
    return VP_RESULT_OK;
}

static vp_result_t vp_logging_emit_locked(vp_logging_t *logging,
                                          const vp_log_record_t *record)
{
    uint8_t index;
    uint8_t lowest_priority = VP_LOG_PRIORITY_COUNT;
    int8_t eviction_index = -1;

    if (logging == NULL || !logging->initialized || record == NULL ||
        record->type < VP_LOG_RECORD_EVENT ||
        record->type > VP_LOG_RECORD_TIMING_DIAGNOSTIC ||
        record->priority >= VP_LOG_PRIORITY_COUNT ||
        record->payload_length > VP_LOGGING_MAX_PAYLOAD) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (logging->storage_full && record->priority < VP_LOG_PRIORITY_SAFETY) {
        vp_logging_count_drop(logging, record->priority);
        return VP_RESULT_NOT_READY;
    }

    if (logging->count >= logging->config.capacity) {
        for (index = 0U; index < logging->count; index++) {
            const uint8_t queued_priority = logging->queue[index].priority;
            if (queued_priority < record->priority && queued_priority < lowest_priority) {
                lowest_priority = queued_priority;
                eviction_index = (int8_t)index;
            }
        }
        if (eviction_index < 0) {
            vp_logging_count_drop(logging, record->priority);
            return VP_RESULT_NOT_READY;
        }
        vp_logging_count_drop(logging, logging->queue[(uint8_t)eviction_index].priority);
        vp_logging_remove_at(logging, (uint8_t)eviction_index);
    }

    logging->queue[logging->count++] = *record;
    if (logging->count > logging->queue_high_watermark) {
        logging->queue_high_watermark = logging->count;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_logging_emit(vp_logging_t *logging,
                            const vp_log_record_t *record)
{
    vp_result_t result;
    if (logging == NULL || record == NULL || !logging->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!logging->config.try_lock(logging->config.lock_context)) {
        return VP_RESULT_NOT_READY;
    }
    result = vp_logging_emit_locked(logging, record);
    logging->config.unlock(logging->config.lock_context);
    return result;
}

static vp_result_t vp_logging_drain_one_locked(vp_logging_t *logging)
{
    uint8_t index;
    uint8_t selected = 0U;
    uint8_t selected_priority = 0U;
    vp_result_t result;

    if (logging == NULL || !logging->initialized ||
        logging->sink.write_record == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (logging->storage_full) {
        return VP_RESULT_NOT_READY;
    }
    if (logging->count == 0U) {
        return VP_RESULT_NOT_READY;
    }
    for (index = 1U; index < logging->count; index++) {
        if (logging->queue[index].priority > selected_priority) {
            selected = index;
            selected_priority = logging->queue[index].priority;
        }
    }

    result = logging->sink.write_record(logging->sink.context,
                                        &logging->queue[selected]);
    if (result == VP_RESULT_OK) {
        vp_logging_remove_at(logging, selected);
        logging->records_written++;
        return VP_RESULT_OK;
    }
    if (result == VP_RESULT_NOT_READY) {
        logging->storage_full = true;
        vp_logging_drop_below_safety(logging);
        return VP_RESULT_NOT_READY;
    }
    logging->storage_errors++;
    return result;
}

vp_result_t vp_logging_drain_one(vp_logging_t *logging)
{
    vp_result_t result;
    if (logging == NULL || !logging->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!logging->config.try_lock(logging->config.lock_context)) {
        return VP_RESULT_NOT_READY;
    }
    result = vp_logging_drain_one_locked(logging);
    logging->config.unlock(logging->config.lock_context);
    return result;
}

vp_result_t vp_logging_storage_recovered(vp_logging_t *logging)
{
    if (logging == NULL || !logging->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!logging->config.try_lock(logging->config.lock_context)) {
        return VP_RESULT_NOT_READY;
    }
    logging->storage_full = false;
    logging->config.unlock(logging->config.lock_context);
    return VP_RESULT_OK;
}

vp_result_t vp_logging_get_stats(const vp_logging_t *logging,
                                 vp_logging_stats_t *out_stats)
{
    if (logging == NULL || out_stats == NULL || !logging->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!logging->config.try_lock(logging->config.lock_context)) {
        return VP_RESULT_NOT_READY;
    }
    memcpy(out_stats->dropped_by_priority, logging->dropped_by_priority,
           sizeof(out_stats->dropped_by_priority));
    out_stats->records_written = logging->records_written;
    out_stats->storage_errors = logging->storage_errors;
    out_stats->queued_records = logging->count;
    out_stats->queue_high_watermark = logging->queue_high_watermark;
    out_stats->storage_full = logging->storage_full;
    logging->config.unlock(logging->config.lock_context);
    return VP_RESULT_OK;
}
