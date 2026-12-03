#ifndef VEGAPILOT_MAVLINK_PARAMETER_PROTOCOL_H
#define VEGAPILOT_MAVLINK_PARAMETER_PROTOCOL_H

#include "../../parameters/parameters.h"
#include "mavlink_identity.h"
#include "mavlink_tx_queue.h"

#define VP_MAVLINK_MSG_ID_PARAM_REQUEST_READ 20U
#define VP_MAVLINK_MSG_ID_PARAM_REQUEST_LIST 21U
#define VP_MAVLINK_MSG_ID_PARAM_VALUE 22U
#define VP_MAVLINK_MSG_ID_PARAM_SET 23U

typedef bool (*vp_mavlink_parameter_armed_fn)(void *context);
typedef vp_result_t (*vp_mavlink_parameter_write_policy_fn)(
    void *context,
    const vp_parameter_definition_t *definition,
    const vp_parameter_typed_value_t *value,
    bool vehicle_armed);

typedef struct {
    vp_parameters_t *parameters;
    vp_mavlink_tx_queue_t *tx_queue;
    const vp_mavlink_identity_t *identity;
    vp_mavlink_crc_extra_fn get_crc_extra;
    void *dialect_context;
    vp_mavlink_parameter_armed_fn is_armed;
    void *armed_context;
    vp_mavlink_parameter_write_policy_fn authorize_write;
    void *write_policy_context;
    uint8_t next_sequence;
    uint16_t list_cursor;
    bool list_active;
    uint32_t requests_handled;
    uint32_t rejected_requests;
    uint32_t set_failures;
    uint32_t queued_values;
} vp_mavlink_parameter_protocol_t;

vp_result_t vp_mavlink_parameter_protocol_initialize(
    vp_mavlink_parameter_protocol_t *protocol,
    vp_parameters_t *parameters,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_parameter_armed_fn is_armed,
    void *armed_context,
    vp_mavlink_parameter_write_policy_fn authorize_write,
    void *write_policy_context);

/* Handles PARAM_REQUEST_LIST, PARAM_REQUEST_READ and PARAM_SET. Call only
 * after the router has authorized the source. A recognized request is
 * consumed; replies are encoded and queued through the shared TX queue. */
vp_result_t vp_mavlink_parameter_protocol_handle(
    vp_mavlink_parameter_protocol_t *protocol,
    const vp_mavlink_message_t *message);

/* Emits at most one PARAM_VALUE from an active list transfer. Poll often so
 * other scheduled traffic can share the queue and link. */
vp_result_t vp_mavlink_parameter_protocol_poll(
    vp_mavlink_parameter_protocol_t *protocol);

#endif /* VEGAPILOT_MAVLINK_PARAMETER_PROTOCOL_H */
