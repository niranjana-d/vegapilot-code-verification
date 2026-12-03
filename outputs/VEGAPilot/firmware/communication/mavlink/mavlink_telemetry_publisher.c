#include "mavlink_telemetry_publisher.h"

#include <string.h>

vp_result_t vp_mavlink_telemetry_publisher_initialize(
    vp_mavlink_telemetry_publisher_t *publisher,
    vp_mavlink_telemetry_scheduler_t *scheduler,
    vp_mavlink_tx_queue_t *tx_queue,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_telemetry_build_fn build_message,
    void *builder_context)
{
    if (publisher == NULL || scheduler == NULL || tx_queue == NULL ||
        get_crc_extra == NULL || build_message == NULL ||
        vp_mavlink_identity_validate(identity) != VP_RESULT_OK) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(publisher, 0, sizeof(*publisher));
    publisher->scheduler = scheduler;
    publisher->tx_queue = tx_queue;
    publisher->get_crc_extra = get_crc_extra;
    publisher->dialect_context = dialect_context;
    publisher->builder_context = builder_context;
    publisher->build_message = build_message;
    publisher->identity = identity;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_telemetry_publisher_poll(
    vp_mavlink_telemetry_publisher_t *publisher,
    vp_time_us_t now_us,
    vp_mavlink_telemetry_publish_report_t *out_report)
{
    vp_mavlink_telemetry_due_t due;
    vp_mavlink_message_t message;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    vp_result_t result;

    if (publisher == NULL || out_report == NULL || publisher->scheduler == NULL ||
        publisher->tx_queue == NULL || publisher->get_crc_extra == NULL ||
        publisher->build_message == NULL ||
        vp_mavlink_identity_validate(publisher->identity) != VP_RESULT_OK) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_report, 0, sizeof(*out_report));
    result = vp_mavlink_telemetry_scheduler_poll(publisher->scheduler, now_us,
                                                  &due);
    if (result != VP_RESULT_OK) {
        out_report->result = result;
        return result;
    }
    out_report->stream_id = due.stream_id;
    out_report->priority = due.priority;
    memset(&message, 0, sizeof(message));
    result = publisher->build_message(publisher->builder_context, due.stream_id,
                                      &message);
    if (result != VP_RESULT_OK) {
        publisher->build_failures++;
        out_report->result = result;
        return result;
    }
    message.version = publisher->identity->wire_version;
    message.sequence = publisher->next_sequence++;
    message.system_id = publisher->identity->local_system_id;
    message.component_id = publisher->identity->local_component_id;
    result = vp_mavlink_encode(&message, publisher->get_crc_extra,
                               publisher->dialect_context, frame,
                               sizeof(frame), &frame_length);
    if (result != VP_RESULT_OK) {
        publisher->encode_failures++;
        out_report->result = result;
        return result;
    }
    out_report->sequence = message.sequence;
    result = vp_mavlink_tx_queue_enqueue(publisher->tx_queue, frame,
                                         frame_length, due.priority);
    if (result == VP_RESULT_NOT_READY) {
        publisher->congestion_drops++;
    } else if (result == VP_RESULT_OK) {
        publisher->queued_frames++;
    }
    out_report->result = result;
    return result;
}
