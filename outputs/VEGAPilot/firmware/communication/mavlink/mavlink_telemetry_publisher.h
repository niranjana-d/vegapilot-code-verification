#ifndef VEGAPILOT_MAVLINK_TELEMETRY_PUBLISHER_H
#define VEGAPILOT_MAVLINK_TELEMETRY_PUBLISHER_H

#include "mavlink_telemetry_scheduler.h"

typedef vp_result_t (*vp_mavlink_telemetry_build_fn)(
    void *context,
    uint16_t stream_id,
    vp_mavlink_message_t *out_message);

typedef struct {
    vp_mavlink_telemetry_scheduler_t *scheduler;
    vp_mavlink_tx_queue_t *tx_queue;
    vp_mavlink_crc_extra_fn get_crc_extra;
    void *dialect_context;
    void *builder_context;
    vp_mavlink_telemetry_build_fn build_message;
    const vp_mavlink_identity_t *identity;
    uint8_t next_sequence;
    uint32_t build_failures;
    uint32_t encode_failures;
    uint32_t congestion_drops;
    uint32_t queued_frames;
} vp_mavlink_telemetry_publisher_t;

typedef struct {
    uint16_t stream_id;
    uint8_t priority;
    uint8_t sequence;
    vp_result_t result;
} vp_mavlink_telemetry_publish_report_t;

/* Publisher centralizes local IDs, sequence assignment, generated-dialect
 * CRC lookup, frame encoding, and queue admission for one due stream. */
vp_result_t vp_mavlink_telemetry_publisher_initialize(
    vp_mavlink_telemetry_publisher_t *publisher,
    vp_mavlink_telemetry_scheduler_t *scheduler,
    vp_mavlink_tx_queue_t *tx_queue,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_telemetry_build_fn build_message,
    void *builder_context);

/* Schedules/builds/encodes/enqueues no more than one due stream. */
vp_result_t vp_mavlink_telemetry_publisher_poll(
    vp_mavlink_telemetry_publisher_t *publisher,
    vp_time_us_t now_us,
    vp_mavlink_telemetry_publish_report_t *out_report);

#endif /* VEGAPILOT_MAVLINK_TELEMETRY_PUBLISHER_H */
