#include "mavlink_common_adapter.h"

#include <string.h>

vp_result_t vp_mavlink_common_crc_extra(void *context,
                                        uint32_t message_id,
                                        uint8_t *out_crc_extra)
{
    const mavlink_msg_entry_t *entry;

    (void)context;
    if (out_crc_extra == NULL || message_id > 0x00FFFFFFUL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    entry = mavlink_get_msg_entry(message_id);
    if (entry == NULL) {
        return VP_RESULT_UNSUPPORTED;
    }
    *out_crc_extra = entry->crc_extra;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_common_import(const mavlink_message_t *generated,
                                     vp_mavlink_message_t *out_message)
{
    uint8_t version;
    uint32_t message_id;

    if (generated == NULL || out_message == NULL || generated->sysid == 0U ||
        generated->sysid > UINT8_MAX ||
        generated->compid == 0U || generated->len > VP_MAVLINK_MAX_PAYLOAD) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    if (generated->magic == MAVLINK_STX_MAVLINK1) {
        version = 1U;
        if (generated->msgid > 255U) {
            return VP_RESULT_DATA_INVALID;
        }
    } else if (generated->magic == MAVLINK_STX) {
        version = 2U;
        if (generated->incompat_flags != 0U) {
            return VP_RESULT_UNSUPPORTED;
        }
    } else {
        return VP_RESULT_DATA_INVALID;
    }

    message_id = generated->msgid;
    memset(out_message, 0, sizeof(*out_message));
    out_message->version = version;
    out_message->sequence = generated->seq;
    out_message->system_id = generated->sysid;
    out_message->component_id = generated->compid;
    out_message->compatibility_flags = version == 2U
        ? generated->compat_flags : 0U;
    out_message->message_id = message_id;
    out_message->payload_length = generated->len;
    if (generated->len > 0U) {
        memcpy(out_message->payload, _MAV_PAYLOAD(generated), generated->len);
    }
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_common_import_verified(
    const mavlink_message_t *generated,
    vp_mavlink_signature_verify_fn verify_signature,
    void *signature_context,
    vp_mavlink_message_t *out_message)
{
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t checksum_offset;
    uint16_t frame_length;
    uint16_t index;
    uint32_t message_id;
    vp_mavlink_parser_t parser;
    vp_mavlink_message_t candidate;
    vp_result_t result;
    bool ready = false;

    if (generated == NULL || out_message == NULL || generated->sysid == 0U ||
        generated->sysid > UINT8_MAX || generated->compid == 0U ||
        generated->len > VP_MAVLINK_MAX_PAYLOAD) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (generated->magic != MAVLINK_STX) {
        return vp_mavlink_common_import(generated, out_message);
    }
    if ((generated->incompat_flags & VP_MAVLINK_INCOMPAT_FLAG_SIGNED) == 0U) {
        return vp_mavlink_common_import(generated, out_message);
    }
    if (generated->incompat_flags != VP_MAVLINK_INCOMPAT_FLAG_SIGNED) {
        return VP_RESULT_UNSUPPORTED;
    }
    if (verify_signature == NULL) return VP_RESULT_UNSUPPORTED;

    message_id = generated->msgid;
    checksum_offset = (uint16_t)(10U + generated->len);
    frame_length = (uint16_t)(checksum_offset + 2U +
                              VP_MAVLINK_SIGNATURE_LENGTH);
    frame[0] = 0xFDU;
    frame[1] = generated->len;
    frame[2] = generated->incompat_flags;
    frame[3] = generated->compat_flags;
    frame[4] = generated->seq;
    frame[5] = (uint8_t)generated->sysid;
    frame[6] = generated->compid;
    frame[7] = (uint8_t)message_id;
    frame[8] = (uint8_t)(message_id >> 8);
    frame[9] = (uint8_t)(message_id >> 16);
    if (generated->len > 0U) {
        memcpy(&frame[10], _MAV_PAYLOAD(generated), generated->len);
    }
    frame[checksum_offset] = generated->ck[0];
    frame[checksum_offset + 1U] = generated->ck[1];
    memcpy(&frame[checksum_offset + 2U], generated->signature,
           VP_MAVLINK_SIGNATURE_LENGTH);

    result = vp_mavlink_parser_initialize(&parser,
        vp_mavlink_common_crc_extra, NULL);
    if (result != VP_RESULT_OK) return result;
    result = vp_mavlink_parser_set_signature_verifier(
        &parser, verify_signature, signature_context);
    if (result != VP_RESULT_OK) return result;
    for (index = 0U; index < frame_length; ++index) {
        result = vp_mavlink_parser_feed(&parser, frame[index], &candidate,
                                        &ready);
        if (result != VP_RESULT_NOT_READY && result != VP_RESULT_OK)
            return result;
    }
    if (!ready || !candidate.signature_verified) return VP_RESULT_DATA_INVALID;
    *out_message = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_common_export(const vp_mavlink_message_t *message,
                                     mavlink_message_t *out_generated)
{
    if (message == NULL || out_generated == NULL ||
        (message->version != 1U && message->version != 2U) ||
        message->system_id == 0U || message->component_id == 0U ||
        message->payload_length > VP_MAVLINK_MAX_PAYLOAD ||
        message->message_id > 0x00FFFFFFUL ||
        (message->version == 1U && message->message_id > 255U)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    memset(out_generated, 0, sizeof(*out_generated));
    out_generated->magic = message->version == 1U
        ? MAVLINK_STX_MAVLINK1 : MAVLINK_STX;
    out_generated->len = message->payload_length;
    out_generated->incompat_flags = 0U;
    out_generated->compat_flags = message->version == 2U
        ? message->compatibility_flags : 0U;
    out_generated->seq = message->sequence;
    out_generated->sysid = message->system_id;
    out_generated->compid = message->component_id;
    out_generated->msgid = message->message_id;
    if (message->payload_length > 0U) {
        memcpy(_MAV_PAYLOAD_NON_CONST(out_generated), message->payload,
               message->payload_length);
    }
    return VP_RESULT_OK;
}
