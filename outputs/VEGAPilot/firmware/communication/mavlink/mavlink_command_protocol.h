#ifndef VEGAPILOT_MAVLINK_COMMAND_PROTOCOL_H
#define VEGAPILOT_MAVLINK_COMMAND_PROTOCOL_H

#include "mavlink_identity.h"
#include "mavlink_tx_queue.h"

#define VP_MAVLINK_MSG_ID_COMMAND_LONG 76U
#define VP_MAVLINK_MSG_ID_COMMAND_INT 75U
#define VP_MAVLINK_MSG_ID_COMMAND_ACK 77U

typedef enum {
    VP_MAV_RESULT_ACCEPTED = 0U,
    VP_MAV_RESULT_TEMPORARILY_REJECTED = 1U,
    VP_MAV_RESULT_DENIED = 2U,
    VP_MAV_RESULT_UNSUPPORTED = 3U,
    VP_MAV_RESULT_FAILED = 4U,
    VP_MAV_RESULT_IN_PROGRESS = 5U,
    VP_MAV_RESULT_CANCELLED = 6U
} vp_mavlink_command_result_t;

typedef struct {
    uint16_t command;
    uint8_t confirmation;
    float parameters[7];
    bool integer_frame;
    uint8_t frame;
    uint8_t current;
    uint8_t autocontinue;
    int32_t x;
    int32_t y;
    float z;
} vp_mavlink_command_long_t;

/* The application must implement an explicit command allowlist and current-
 * state/range checks. This callback must be bounded and must not wait for IO. */
typedef vp_mavlink_command_result_t (*vp_mavlink_command_execute_fn)(
    void *context,
    const vp_mavlink_command_long_t *command);

typedef struct {
    vp_mavlink_tx_queue_t *tx_queue;
    const vp_mavlink_identity_t *identity;
    vp_mavlink_crc_extra_fn get_crc_extra;
    void *dialect_context;
    vp_mavlink_command_execute_fn execute;
    void *execute_context;
    uint8_t next_sequence;
    uint32_t commands_received;
    /* Malformed, unauthorized, invalid-result, or non-accepted commands. */
    uint32_t commands_rejected;
    uint32_t acknowledgements_queued;
} vp_mavlink_command_protocol_t;

vp_result_t vp_mavlink_command_protocol_initialize(
    vp_mavlink_command_protocol_t *protocol,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_command_execute_fn execute,
    void *execute_context);

/* Handles one router-authorized COMMAND_LONG or COMMAND_INT and queues COMMAND_ACK. The
 * router's policy remains responsible for verifying payload length and target
 * fields before dispatch. */
vp_result_t vp_mavlink_command_protocol_handle(
    vp_mavlink_command_protocol_t *protocol,
    const vp_mavlink_message_t *message);

/* Queue a later status update for an asynchronous command. `progress_percent`
 * is 0..100 or UINT8_MAX when the percentage is unknown. */
vp_result_t vp_mavlink_command_protocol_report(
    vp_mavlink_command_protocol_t *protocol,
    uint16_t command,
    vp_mavlink_command_result_t result,
    uint8_t progress_percent,
    uint8_t target_system,
    uint8_t target_component);

#endif /* VEGAPILOT_MAVLINK_COMMAND_PROTOCOL_H */
