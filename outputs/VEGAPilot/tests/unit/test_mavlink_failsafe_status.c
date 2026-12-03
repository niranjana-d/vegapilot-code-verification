#include "mavlink_failsafe_status.h"

#include <assert.h>
#include <string.h>

static vp_result_t status_crc(void *context, uint32_t message_id,
                              uint8_t *out_crc)
{
    (void)context;
    if (out_crc == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (message_id != VP_MAVLINK_MSG_ID_STATUSTEXT) return VP_RESULT_UNSUPPORTED;
    *out_crc = 83U;
    return VP_RESULT_OK;
}

static vp_mavlink_message_t decode_frame(uint8_t *frame, uint16_t length)
{
    vp_mavlink_parser_t parser;
    vp_mavlink_message_t message;
    bool ready = false;
    uint16_t i;
    assert(vp_mavlink_parser_initialize(&parser, status_crc, NULL) == VP_RESULT_OK);
    for (i = 0U; i < length; ++i) {
        vp_result_t result = vp_mavlink_parser_feed(&parser, frame[i], &message, &ready);
        assert(result == VP_RESULT_OK || result == VP_RESULT_NOT_READY);
    }
    assert(ready);
    return message;
}

int main(void)
{
    const vp_mavlink_identity_t identity = {1U, 1U, 255U, 190U, 2U};
    vp_mavlink_tx_queue_t queue;
    vp_mavlink_failsafe_status_t status;
    vp_failsafe_decision_t decision, cleared;
    uint8_t dummy = 0xA5U;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length;
    uint8_t priority;
    uint8_t i;
    vp_mavlink_message_t message;

    vp_mavlink_tx_queue_initialize(&queue);
    assert(vp_mavlink_failsafe_status_initialize(&status, &queue, &identity,
        status_crc, NULL) == VP_RESULT_OK);
    memset(&decision, 0, sizeof(decision));
    decision.action = VP_FAILSAFE_ACTION_REQUEST_MODE;
    decision.priority = VP_FAILSAFE_PRIORITY_COMMUNICATION;
    decision.selected_reason = VP_FAILSAFE_REASON_COMMUNICATION;
    decision.active_reasons = VP_FAILSAFE_REASON_COMMUNICATION;
    decision.target_mode = VP_FLIGHT_MODE_RTL;
    decision.has_target_mode = true;
    assert(vp_mavlink_failsafe_status_observe(&status, &decision) == VP_RESULT_OK);
    assert(vp_mavlink_failsafe_status_observe(&status, &decision) == VP_RESULT_NOT_READY);

    for (i = 0U; i < VP_MAVLINK_TX_QUEUE_CAPACITY; ++i)
        assert(vp_mavlink_tx_queue_enqueue(&queue, &dummy, 1U, 0U) == VP_RESULT_OK);
    assert(vp_mavlink_failsafe_status_publish_one(&status) == VP_RESULT_NOT_READY);
    assert(status.count == 1U && status.congestion_retries == 1U);
    assert(vp_mavlink_tx_queue_dequeue(&queue, frame, sizeof(frame),
        &frame_length, &priority) == VP_RESULT_OK);
    assert(vp_mavlink_failsafe_status_publish_one(&status) == VP_RESULT_OK);
    assert(status.count == 0U);
    assert(vp_mavlink_tx_queue_dequeue(&queue, frame, sizeof(frame),
        &frame_length, &priority) == VP_RESULT_OK);
    assert(priority == VP_MAVLINK_FAILSAFE_STATUS_PRIORITY);
    message = decode_frame(frame, frame_length);
    assert(message.message_id == VP_MAVLINK_MSG_ID_STATUSTEXT &&
           message.payload_length == 1U + strlen("GCS heartbeat lost; failsafe active") &&
           message.payload[0] == 2U);
    assert(memcmp(&message.payload[1], "GCS heartbeat lost; failsafe active",
                  strlen("GCS heartbeat lost; failsafe active")) == 0);

    memset(&cleared, 0, sizeof(cleared));
    assert(vp_mavlink_failsafe_status_observe(&status, &cleared) == VP_RESULT_OK);
    assert(vp_mavlink_failsafe_status_publish_one(&status) == VP_RESULT_OK);
    assert(vp_mavlink_tx_queue_dequeue(&queue, frame, sizeof(frame),
        &frame_length, &priority) == VP_RESULT_OK);
    message = decode_frame(frame, frame_length);
    assert(message.payload[0] == 6U &&
           message.payload_length == 1U + strlen("Failsafe cleared") &&
           memcmp(&message.payload[1], "Failsafe cleared",
                  strlen("Failsafe cleared")) == 0);
    return 0;
}
