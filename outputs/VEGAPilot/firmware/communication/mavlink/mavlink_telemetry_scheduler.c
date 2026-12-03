#include "mavlink_telemetry_scheduler.h"

#include <string.h>

vp_result_t vp_mavlink_telemetry_scheduler_init(
    vp_mavlink_telemetry_scheduler_t *scheduler,
    const vp_mavlink_telemetry_stream_config_t *streams,
    uint8_t stream_count,
    vp_time_us_t start_time_us)
{
    uint8_t i;
    uint8_t j;

    if (scheduler == NULL || streams == NULL || stream_count == 0U ||
        stream_count > VP_MAVLINK_TELEMETRY_MAX_STREAMS) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    for (i = 0U; i < stream_count; i++) {
        if (streams[i].period_us == 0U ||
            start_time_us > UINT64_MAX - streams[i].period_us) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        for (j = 0U; j < i; j++) {
            if (streams[j].stream_id == streams[i].stream_id) {
                return VP_RESULT_INVALID_ARGUMENT;
            }
        }
    }

    memset(scheduler, 0, sizeof(*scheduler));
    scheduler->stream_count = stream_count;
    scheduler->last_poll_us = start_time_us;
    scheduler->initialized = true;
    for (i = 0U; i < stream_count; i++) {
        scheduler->streams[i].config = streams[i];
        scheduler->streams[i].next_due_us = start_time_us + streams[i].period_us;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_telemetry_scheduler_poll(
    vp_mavlink_telemetry_scheduler_t *scheduler,
    vp_time_us_t now_us,
    vp_mavlink_telemetry_due_t *out_due)
{
    uint8_t scanned;

    if (scheduler == NULL || out_due == NULL || !scheduler->initialized ||
        now_us < scheduler->last_poll_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    scheduler->last_poll_us = now_us;
    for (scanned = 0U; scanned < scheduler->stream_count; scanned++) {
        const uint8_t index = (uint8_t)((scheduler->next_scan_index + scanned) %
                                        scheduler->stream_count);
        vp_mavlink_telemetry_stream_state_t *stream = &scheduler->streams[index];
        uint64_t elapsed;
        uint64_t missed;
        uint64_t increment;

        if (now_us < stream->next_due_us) {
            continue;
        }
        elapsed = now_us - stream->next_due_us;
        missed = elapsed / stream->config.period_us;
        increment = stream->config.period_us -
                    (elapsed % stream->config.period_us);
        if (increment > UINT64_MAX - now_us) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        if (missed > UINT32_MAX - stream->missed_releases) {
            stream->missed_releases = UINT32_MAX;
        } else {
            stream->missed_releases += (uint32_t)missed;
        }
        out_due->stream_id = stream->config.stream_id;
        out_due->priority = stream->config.priority;
        out_due->missed_releases = stream->missed_releases;
        out_due->scheduled_release_us = stream->next_due_us;
        stream->next_due_us = now_us + increment;
        scheduler->next_scan_index = (uint8_t)((index + 1U) %
                                               scheduler->stream_count);
        return VP_RESULT_OK;
    }
    return VP_RESULT_NOT_READY;
}
