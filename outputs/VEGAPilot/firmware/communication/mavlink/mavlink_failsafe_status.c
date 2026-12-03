#include "mavlink_failsafe_status.h"

#include <string.h>

#define VP_MAV_SEVERITY_EMERGENCY 0U
#define VP_MAV_SEVERITY_CRITICAL 2U
#define VP_MAV_SEVERITY_WARNING 4U
#define VP_MAV_SEVERITY_INFO 6U

static bool same_decision(const vp_failsafe_decision_t *a,
                          const vp_failsafe_decision_t *b)
{
    return a->action == b->action && a->priority == b->priority &&
        a->active_reasons == b->active_reasons &&
        a->selected_reason == b->selected_reason &&
        a->has_target_mode == b->has_target_mode &&
        (!a->has_target_mode || a->target_mode == b->target_mode) &&
        a->mission_abort_required == b->mission_abort_required &&
        a->disarm_required == b->disarm_required &&
        a->block_mode_commands == b->block_mode_commands &&
        a->critical_latched == b->critical_latched;
}

static const char *reason_text(const vp_failsafe_decision_t *d)
{
    if (d->action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE)
        return "No safe guidance; critical latch";
    if ((d->selected_reason & VP_FAILSAFE_REASON_CRITICAL_CONTROL) != 0U)
        return "Critical control failure";
    if ((d->selected_reason & VP_FAILSAFE_REASON_EMERGENCY_LANDING) != 0U)
        return "Emergency landing requested";
    if ((d->selected_reason & VP_FAILSAFE_REASON_ESTIMATOR) != 0U)
        return "Estimator unhealthy; failsafe active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_GNSS) != 0U)
        return "GNSS unavailable; failsafe active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_BATTERY_CRITICAL) != 0U)
        return "Critical battery; RTL/LAND active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_BATTERY_INVALID) != 0U)
        return "Battery data invalid";
    if ((d->selected_reason & VP_FAILSAFE_REASON_COMMUNICATION) != 0U)
        return "GCS heartbeat lost; failsafe active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_RECEIVER) != 0U)
        return "RC receiver lost; failsafe active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_MISSION_ABORT) != 0U)
        return "Mission aborted; failsafe active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_NONCRITICAL) != 0U)
        return "Noncritical fault";
    if ((d->selected_reason & VP_FAILSAFE_REASON_MODE_NOT_READY) != 0U)
        return "Flight mode not ready; failsafe active";
    if ((d->selected_reason & VP_FAILSAFE_REASON_BATTERY_WARNING) != 0U)
        return "Battery warning";
    return "Failsafe action active";
}

static bool decision_active(const vp_failsafe_decision_t *decision)
{
    return decision->action != VP_FAILSAFE_ACTION_CONTINUE ||
        decision->active_reasons != 0U || decision->critical_latched;
}

static vp_result_t make_status_message(const vp_failsafe_decision_t *decision,
                                       bool cleared,
                                       vp_mavlink_message_t *out_message)
{
    const char *text;
    size_t length;
    uint8_t severity;
    if (out_message == NULL || (!cleared && decision == NULL))
        return VP_RESULT_INVALID_ARGUMENT;
    text = cleared ? "Failsafe cleared" : reason_text(decision);
    length = strlen(text);
    if (length >= VP_MAVLINK_STATUSTEXT_TEXT_LENGTH)
        return VP_RESULT_DATA_INVALID;
    if (cleared) severity = VP_MAV_SEVERITY_INFO;
    else if (decision->action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE)
        severity = VP_MAV_SEVERITY_EMERGENCY;
    else if (decision->critical_latched ||
             (decision->action != VP_FAILSAFE_ACTION_CONTINUE &&
              decision->action != VP_FAILSAFE_ACTION_REPORT_WARNING))
        severity = VP_MAV_SEVERITY_CRITICAL;
    else severity = VP_MAV_SEVERITY_WARNING;

    memset(out_message, 0, sizeof(*out_message));
    out_message->message_id = VP_MAVLINK_MSG_ID_STATUSTEXT;
    out_message->payload_length = 51U;
    out_message->payload[0] = severity;
    memcpy(&out_message->payload[1], text, length);
    return VP_RESULT_OK;
}

static bool metadata_valid(const vp_mavlink_failsafe_status_t *s)
{
    return s->read_index < VP_MAVLINK_FAILSAFE_STATUS_CAPACITY &&
        s->write_index < VP_MAVLINK_FAILSAFE_STATUS_CAPACITY &&
        s->count <= VP_MAVLINK_FAILSAFE_STATUS_CAPACITY &&
        ((uint32_t)s->read_index + s->count) %
            VP_MAVLINK_FAILSAFE_STATUS_CAPACITY == s->write_index;
}

vp_result_t vp_mavlink_failsafe_status_initialize(
    vp_mavlink_failsafe_status_t *status,
    vp_mavlink_tx_queue_t *tx_queue,
    const vp_mavlink_identity_t *identity,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context)
{
    if (status == NULL || tx_queue == NULL || get_crc_extra == NULL ||
        vp_mavlink_identity_validate(identity) != VP_RESULT_OK)
        return VP_RESULT_INVALID_ARGUMENT;
    memset(status, 0, sizeof(*status));
    status->tx_queue = tx_queue;
    status->identity = identity;
    status->get_crc_extra = get_crc_extra;
    status->dialect_context = dialect_context;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_failsafe_status_observe(
    vp_mavlink_failsafe_status_t *status,
    const vp_failsafe_decision_t *decision)
{
    vp_mavlink_message_t message;
    bool active;
    vp_result_t result;
    if (status == NULL || decision == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (!metadata_valid(status)) return VP_RESULT_DATA_INVALID;
    if ((int32_t)decision->action < (int32_t)VP_FAILSAFE_ACTION_CONTINUE ||
        decision->action > VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE)
        return VP_RESULT_DATA_INVALID;
    active = decision_active(decision);
    if (!active) {
        if (!status->active_event_observed) return VP_RESULT_NOT_READY;
        if (status->has_observed_decision && same_decision(
                &status->last_observed_decision, decision)) return VP_RESULT_NOT_READY;
    } else if (status->has_observed_decision && same_decision(
                   &status->last_observed_decision, decision)) {
        return VP_RESULT_NOT_READY;
    }
    if (status->count >= VP_MAVLINK_FAILSAFE_STATUS_CAPACITY) return VP_RESULT_NOT_READY;
    result = make_status_message(decision, !active, &message);
    if (result != VP_RESULT_OK) return result;
    status->messages[status->write_index] = message;
    status->write_index = (uint8_t)((status->write_index + 1U) %
                                    VP_MAVLINK_FAILSAFE_STATUS_CAPACITY);
    status->count++;
    status->last_observed_decision = *decision;
    status->has_observed_decision = true;
    status->active_event_observed = active;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_failsafe_status_publish_one(
    vp_mavlink_failsafe_status_t *status)
{
    vp_mavlink_message_t message;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    vp_result_t result;
    if (status == NULL || status->tx_queue == NULL || status->identity == NULL ||
        status->get_crc_extra == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (!metadata_valid(status)) return VP_RESULT_DATA_INVALID;
    if (status->count == 0U) return VP_RESULT_NOT_READY;
    message = status->messages[status->read_index];
    message.version = status->identity->wire_version;
    message.sequence = status->next_sequence;
    message.system_id = status->identity->local_system_id;
    message.component_id = status->identity->local_component_id;
    result = vp_mavlink_encode(&message, status->get_crc_extra,
                               status->dialect_context, frame, sizeof(frame),
                               &frame_length);
    if (result != VP_RESULT_OK) {
        status->encode_failures++;
        return result;
    }
    result = vp_mavlink_tx_queue_enqueue(status->tx_queue, frame,
        frame_length, VP_MAVLINK_FAILSAFE_STATUS_PRIORITY);
    if (result != VP_RESULT_OK) {
        if (result == VP_RESULT_NOT_READY) status->congestion_retries++;
        return result;
    }
    status->next_sequence++;
    status->read_index = (uint8_t)((status->read_index + 1U) %
                                   VP_MAVLINK_FAILSAFE_STATUS_CAPACITY);
    status->count--;
    status->queued_messages++;
    return VP_RESULT_OK;
}
