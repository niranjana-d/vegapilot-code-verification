#ifndef VEGAPILOT_MAVLINK_TELEMETRY_SCHEDULER_H
#define VEGAPILOT_MAVLINK_TELEMETRY_SCHEDULER_H

#include "mavlink_tx_queue.h"

#define VP_MAVLINK_TELEMETRY_MAX_STREAMS 8U

typedef struct {
    uint16_t stream_id;
    uint32_t period_us;
    uint8_t priority;
} vp_mavlink_telemetry_stream_config_t;

typedef struct {
    vp_mavlink_telemetry_stream_config_t config;
    vp_time_us_t next_due_us;
    uint32_t missed_releases;
} vp_mavlink_telemetry_stream_state_t;

typedef struct {
    vp_mavlink_telemetry_stream_state_t streams[VP_MAVLINK_TELEMETRY_MAX_STREAMS];
    vp_time_us_t last_poll_us;
    uint8_t stream_count;
    uint8_t next_scan_index;
    bool initialized;
} vp_mavlink_telemetry_scheduler_t;

typedef struct {
    uint16_t stream_id;
    uint8_t priority;
    uint32_t missed_releases;
    vp_time_us_t scheduled_release_us;
} vp_mavlink_telemetry_due_t;

/* Periods and priorities are explicit integration choices; first release is
 * one period after start_time_us. No dialect message IDs or hardware rates are
 * assumed here. */
vp_result_t vp_mavlink_telemetry_scheduler_init(
    vp_mavlink_telemetry_scheduler_t *scheduler,
    const vp_mavlink_telemetry_stream_config_t *streams,
    uint8_t stream_count,
    vp_time_us_t start_time_us);

/* Returns at most one due stream. Late releases are skipped, never replayed as
 * a burst. Calls must use a monotonic timestamp. */
vp_result_t vp_mavlink_telemetry_scheduler_poll(
    vp_mavlink_telemetry_scheduler_t *scheduler,
    vp_time_us_t now_us,
    vp_mavlink_telemetry_due_t *out_due);

#endif /* VEGAPILOT_MAVLINK_TELEMETRY_SCHEDULER_H */
