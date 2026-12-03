#ifndef VEGAPILOT_MAVLINK_FAILSAFE_STATUS_H
#define VEGAPILOT_MAVLINK_FAILSAFE_STATUS_H

#include "mavlink_tx_queue.h"
#include "../../failsafe/failsafe.h"

#define VP_MAVLINK_MSG_ID_STATUSTEXT 253U
#define VP_MAVLINK_STATUSTEXT_TEXT_LENGTH 50U
#define VP_MAVLINK_FAILSAFE_STATUS_CAPACITY 4U
#define VP_MAVLINK_FAILSAFE_STATUS_PRIORITY 255U

typedef struct {
    vp_mavlink_message_t messages[VP_MAVLINK_FAILSAFE_STATUS_CAPACITY];
    uint8_t read_index;
    uint8_t write_index;
    uint8_t count;
    bool has_observed_decision;
    bool active_event_observed;
    vp_failsafe_decision_t last_observed_decision;
    vp_mavlink_tx_queue_t *tx_queue;
    const vp_mavlink_identity_t *identity;
    vp_mavlink_crc_extra_fn get_crc_extra;
    void *dialect_context;
    uint8_t next_sequence;
    uint32_t queued_messages;
    uint32_t congestion_retries;
    uint32_t encode_failures;
} vp_mavlink_failsafe_status_t;

vp_result_t vp_mavlink_failsafe_status_initialize(
    vp_mavlink_failsafe_status_t *status,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context);

/* Queue a new failsafe decision or a cleared notice once per state change. */
vp_result_t vp_mavlink_failsafe_status_observe(
    vp_mavlink_failsafe_status_t *status,
    const vp_failsafe_decision_t *decision);

/* Attempts one high-priority STATUSTEXT; queue/encode failure retains the event. */
vp_result_t vp_mavlink_failsafe_status_publish_one(
    vp_mavlink_failsafe_status_t *status);

#endif
