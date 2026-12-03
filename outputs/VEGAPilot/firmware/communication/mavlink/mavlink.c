#include "mavlink.h"
#include "mavlink_signing.h"

#include <string.h>

#define VP_MAVLINK_V1_STX 0xFEU
#define VP_MAVLINK_V2_STX 0xFDU

static void vp_mavlink_crc_accumulate(uint8_t byte, uint16_t *crc)
{
    uint8_t tmp = byte ^ (uint8_t)(*crc & 0xFFU);
    tmp = (uint8_t)(tmp ^ (uint8_t)(tmp << 4));
    *crc = (uint16_t)((*crc >> 8) ^ ((uint16_t)tmp << 8) ^
                      ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

static void vp_mavlink_parser_clear_frame(vp_mavlink_parser_t *parser)
{
    parser->bytes_used = 0U;
    parser->expected_frame_length = 0U;
    parser->in_frame = false;
}

static void vp_mavlink_parser_restart_on_magic(vp_mavlink_parser_t *parser,
                                                uint8_t byte)
{
    vp_mavlink_parser_clear_frame(parser);
    if (byte == VP_MAVLINK_V1_STX || byte == VP_MAVLINK_V2_STX) {
        parser->frame[0] = byte;
        parser->bytes_used = 1U;
        parser->in_frame = true;
    }
}

void vp_mavlink_parser_reset(vp_mavlink_parser_t *parser)
{
    if (parser != NULL) {
        vp_mavlink_parser_clear_frame(parser);
    }
}

vp_result_t vp_mavlink_parser_set_signature_verifier(
    vp_mavlink_parser_t *parser,
    vp_mavlink_signature_verify_fn verify_signature,
    void *signature_context)
{
    if (parser == NULL || parser->get_crc_extra == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    vp_mavlink_parser_reset(parser);
    parser->verify_signature = verify_signature;
    parser->signature_context = signature_context;
    return VP_RESULT_OK;
}

static uint32_t vp_mavlink_message_id(const uint8_t *frame, uint8_t version)
{
    if (version == 1U) {
        return frame[5];
    }
    return (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) |
           ((uint32_t)frame[9] << 16);
}

static vp_result_t vp_mavlink_parse_complete_frame(
    vp_mavlink_parser_t *parser, vp_mavlink_message_t *out_message)
{
    const uint8_t *frame = parser->frame;
    const uint8_t version = frame[0] == VP_MAVLINK_V1_STX ? 1U : 2U;
    const bool signed_frame = version == 2U &&
        (frame[2] & VP_MAVLINK_INCOMPAT_FLAG_SIGNED) != 0U;
    const uint8_t payload_length = frame[1];
    const uint16_t checksum_offset = version == 1U
        ? (uint16_t)(6U + payload_length)
        : (uint16_t)(10U + payload_length);
    const uint16_t received_checksum = (uint16_t)frame[checksum_offset] |
        ((uint16_t)frame[checksum_offset + 1U] << 8);
    const uint32_t message_id = vp_mavlink_message_id(frame, version);
    uint8_t crc_extra;
    uint16_t crc = 0xFFFFU;
    uint16_t index;
    vp_result_t result;

    result = parser->get_crc_extra(parser->dialect_context, message_id,
                                   &crc_extra);
    if (result != VP_RESULT_OK) {
        return VP_RESULT_UNSUPPORTED;
    }
    for (index = 1U; index < checksum_offset; index++) {
        vp_mavlink_crc_accumulate(frame[index], &crc);
    }
    vp_mavlink_crc_accumulate(crc_extra, &crc);
    if (crc != received_checksum) {
        return VP_RESULT_DATA_INVALID;
    }
    if (signed_frame) {
        uint16_t packet_length = (uint16_t)(checksum_offset + 2U);
        vp_result_t signature_result;
        if (parser->verify_signature == NULL) return VP_RESULT_UNSUPPORTED;
        signature_result = parser->verify_signature(
            parser->signature_context, frame, packet_length,
            &frame[packet_length]);
        if (signature_result != VP_RESULT_OK) return signature_result;
    }

    memset(out_message, 0, sizeof(*out_message));
    out_message->version = version;
    if (version == 1U) {
        out_message->sequence = frame[2];
        out_message->system_id = frame[3];
        out_message->component_id = frame[4];
        out_message->payload_length = payload_length;
        if (payload_length > 0U) {
            memcpy(out_message->payload, &frame[6], payload_length);
        }
    } else {
        out_message->sequence = frame[4];
        out_message->system_id = frame[5];
        out_message->component_id = frame[6];
        out_message->compatibility_flags = frame[3];
        out_message->message_id = message_id;
        out_message->payload_length = payload_length;
        if (payload_length > 0U) {
            memcpy(out_message->payload, &frame[10], payload_length);
        }
    }
    if (version == 1U) {
        out_message->message_id = message_id;
    }
    out_message->signature_verified = signed_frame;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_parser_initialize(vp_mavlink_parser_t *parser,
                                         vp_mavlink_crc_extra_fn get_crc_extra,
                                         void *dialect_context)
{
    if (parser == NULL || get_crc_extra == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(parser, 0, sizeof(*parser));
    parser->get_crc_extra = get_crc_extra;
    parser->dialect_context = dialect_context;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_parser_feed(vp_mavlink_parser_t *parser,
                                   uint8_t byte,
                                   vp_mavlink_message_t *out_message,
                                   bool *out_message_ready)
{
    vp_result_t result;

    if (parser == NULL || out_message == NULL || out_message_ready == NULL ||
        parser->get_crc_extra == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_message_ready = false;
    if (!parser->in_frame) {
        if (byte == VP_MAVLINK_V1_STX || byte == VP_MAVLINK_V2_STX) {
            parser->frame[0] = byte;
            parser->bytes_used = 1U;
            parser->in_frame = true;
        }
        return VP_RESULT_NOT_READY;
    }
    if (parser->bytes_used >= VP_MAVLINK_MAX_FRAME_LENGTH) {
        parser->invalid_frames++;
        vp_mavlink_parser_restart_on_magic(parser, byte);
        return VP_RESULT_DATA_INVALID;
    }
    parser->frame[parser->bytes_used++] = byte;

    if (parser->bytes_used == 2U && parser->frame[0] == VP_MAVLINK_V1_STX) {
        parser->expected_frame_length = (uint16_t)(8U + parser->frame[1]);
    } else if (parser->bytes_used == 3U &&
               parser->frame[0] == VP_MAVLINK_V2_STX) {
        if ((parser->frame[2] & (uint8_t)~VP_MAVLINK_INCOMPAT_FLAG_SIGNED) != 0U) {
            parser->unsupported_frames++;
            vp_mavlink_parser_restart_on_magic(parser, byte);
            return VP_RESULT_UNSUPPORTED;
        }
        parser->expected_frame_length = (uint16_t)(12U + parser->frame[1] +
            (((parser->frame[2] & VP_MAVLINK_INCOMPAT_FLAG_SIGNED) != 0U)
                ? VP_MAVLINK_SIGNATURE_LENGTH : 0U));
    }

    if (parser->expected_frame_length == 0U ||
        parser->bytes_used < parser->expected_frame_length) {
        return VP_RESULT_NOT_READY;
    }
    if (parser->bytes_used > parser->expected_frame_length) {
        parser->invalid_frames++;
        vp_mavlink_parser_restart_on_magic(parser, byte);
        return VP_RESULT_DATA_INVALID;
    }

    result = vp_mavlink_parse_complete_frame(parser, out_message);
    if (result == VP_RESULT_OK) {
        parser->valid_frames++;
        *out_message_ready = true;
    } else if (result == VP_RESULT_UNSUPPORTED) {
        parser->unsupported_frames++;
    } else {
        parser->invalid_frames++;
    }
    vp_mavlink_parser_clear_frame(parser);
    return result;
}

static vp_result_t vp_mavlink_encode_with_incompat_flags(
                              const vp_mavlink_message_t *message,
                              vp_mavlink_crc_extra_fn get_crc_extra,
                              void *dialect_context,
                              uint8_t incompat_flags,
                              uint8_t *out_frame,
                              uint16_t out_frame_capacity,
                              uint16_t *out_frame_length)
{
    uint8_t payload_length;
    uint8_t crc_extra;
    uint16_t checksum_offset;
    uint16_t frame_length;
    uint16_t crc = 0xFFFFU;
    uint16_t index;
    vp_result_t result;

    if (message == NULL || get_crc_extra == NULL || out_frame == NULL ||
        out_frame_length == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_frame_length = 0U;
    if ((message->version != 1U && message->version != 2U) ||
        message->system_id == 0U || message->component_id == 0U ||
        message->message_id > 0xFFFFFFU ||
        (message->version == 1U &&
         (message->message_id > 255U || incompat_flags != 0U)) ||
        (message->version == 2U &&
         (incompat_flags & (uint8_t)~VP_MAVLINK_INCOMPAT_FLAG_SIGNED) != 0U)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = get_crc_extra(dialect_context, message->message_id, &crc_extra);
    if (result != VP_RESULT_OK) {
        return VP_RESULT_UNSUPPORTED;
    }

    payload_length = message->payload_length;
    if (message->version == 2U) {
        /* MAVLink 2 trims trailing zero extension bytes, retaining one byte. */
        while (payload_length > 1U && message->payload[payload_length - 1U] == 0U) {
            payload_length--;
        }
        frame_length = (uint16_t)(12U + payload_length);
        checksum_offset = (uint16_t)(10U + payload_length);
    } else {
        frame_length = (uint16_t)(8U + payload_length);
        checksum_offset = (uint16_t)(6U + payload_length);
    }
    if (out_frame_capacity < frame_length) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    if (message->version == 1U) {
        out_frame[0] = VP_MAVLINK_V1_STX;
        out_frame[1] = payload_length;
        out_frame[2] = message->sequence;
        out_frame[3] = message->system_id;
        out_frame[4] = message->component_id;
        out_frame[5] = (uint8_t)message->message_id;
        if (payload_length > 0U) {
            memcpy(&out_frame[6], message->payload, payload_length);
        }
    } else {
        out_frame[0] = VP_MAVLINK_V2_STX;
        out_frame[1] = payload_length;
        out_frame[2] = incompat_flags;
        out_frame[3] = message->compatibility_flags;
        out_frame[4] = message->sequence;
        out_frame[5] = message->system_id;
        out_frame[6] = message->component_id;
        out_frame[7] = (uint8_t)(message->message_id & 0xFFU);
        out_frame[8] = (uint8_t)((message->message_id >> 8) & 0xFFU);
        out_frame[9] = (uint8_t)((message->message_id >> 16) & 0xFFU);
        if (payload_length > 0U) {
            memcpy(&out_frame[10], message->payload, payload_length);
        }
    }
    for (index = 1U; index < checksum_offset; index++) {
        vp_mavlink_crc_accumulate(out_frame[index], &crc);
    }
    vp_mavlink_crc_accumulate(crc_extra, &crc);
    out_frame[checksum_offset] = (uint8_t)(crc & 0xFFU);
    out_frame[checksum_offset + 1U] = (uint8_t)(crc >> 8);
    *out_frame_length = frame_length;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_encode(const vp_mavlink_message_t *message,
                              vp_mavlink_crc_extra_fn get_crc_extra,
                              void *dialect_context,
                              uint8_t *out_frame,
                              uint16_t out_frame_capacity,
                              uint16_t *out_frame_length)
{
    return vp_mavlink_encode_with_incompat_flags(message, get_crc_extra,
        dialect_context, 0U, out_frame, out_frame_capacity, out_frame_length);
}

vp_result_t vp_mavlink_encode_signed(
    const vp_mavlink_message_t *message,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_signing_t *signing,
    uint64_t now_timestamp_10us,
    uint8_t *out_frame,
    uint16_t out_frame_capacity,
    uint16_t *out_frame_length)
{
    uint16_t packet_length = 0U;
    vp_result_t result;
    if (out_frame_length == NULL) return VP_RESULT_INVALID_ARGUMENT;
    *out_frame_length = 0U;
    if (message == NULL || signing == NULL || out_frame == NULL ||
        message->version != 2U ||
        out_frame_capacity < VP_MAVLINK_SIGNATURE_LENGTH) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_mavlink_encode_with_incompat_flags(message, get_crc_extra,
        dialect_context, VP_MAVLINK_INCOMPAT_FLAG_SIGNED, out_frame,
        (uint16_t)(out_frame_capacity - VP_MAVLINK_SIGNATURE_LENGTH),
        &packet_length);
    if (result != VP_RESULT_OK) return result;
    result = vp_mavlink_signing_sign_frame(signing, out_frame, packet_length,
        now_timestamp_10us, &out_frame[packet_length]);
    if (result != VP_RESULT_OK) return result;
    *out_frame_length = (uint16_t)(packet_length + VP_MAVLINK_SIGNATURE_LENGTH);
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_sign_encoded_frame(
    const uint8_t *unsigned_frame,
    uint16_t unsigned_frame_length,
    vp_mavlink_crc_extra_fn get_crc_extra,
    void *dialect_context,
    vp_mavlink_signing_t *signing,
    uint64_t now_timestamp_10us,
    uint8_t *out_frame,
    uint16_t out_frame_capacity,
    uint16_t *out_frame_length)
{
    vp_mavlink_message_t message;
    uint32_t message_id;
    uint16_t checksum_offset;
    uint16_t received_checksum;
    uint16_t crc = 0xFFFFU;
    uint16_t index;
    uint8_t crc_extra;
    vp_result_t result;

    if (unsigned_frame == NULL || get_crc_extra == NULL || signing == NULL ||
        out_frame == NULL || out_frame_length == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_frame_length = 0U;
    if (unsigned_frame_length < 12U ||
        unsigned_frame_length > VP_MAVLINK_UNSIGNED_MAX_FRAME_LENGTH ||
        unsigned_frame[0] != VP_MAVLINK_V2_STX ||
        unsigned_frame[2] != 0U ||
        unsigned_frame_length != (uint16_t)(12U + unsigned_frame[1])) {
        return VP_RESULT_DATA_INVALID;
    }
    checksum_offset = (uint16_t)(10U + unsigned_frame[1]);
    received_checksum = (uint16_t)unsigned_frame[checksum_offset] |
        ((uint16_t)unsigned_frame[checksum_offset + 1U] << 8);
    message_id = (uint32_t)unsigned_frame[7] |
        ((uint32_t)unsigned_frame[8] << 8) |
        ((uint32_t)unsigned_frame[9] << 16);
    result = get_crc_extra(dialect_context, message_id, &crc_extra);
    if (result != VP_RESULT_OK) return VP_RESULT_UNSUPPORTED;
    for (index = 1U; index < checksum_offset; ++index) {
        vp_mavlink_crc_accumulate(unsigned_frame[index], &crc);
    }
    vp_mavlink_crc_accumulate(crc_extra, &crc);
    if (crc != received_checksum) return VP_RESULT_DATA_INVALID;

    memset(&message, 0, sizeof(message));
    message.version = 2U;
    message.compatibility_flags = unsigned_frame[3];
    message.sequence = unsigned_frame[4];
    message.system_id = unsigned_frame[5];
    message.component_id = unsigned_frame[6];
    message.message_id = message_id;
    message.payload_length = unsigned_frame[1];
    if (message.payload_length > 0U) {
        memcpy(message.payload, &unsigned_frame[10], message.payload_length);
    }
    return vp_mavlink_encode_signed(&message, get_crc_extra, dialect_context,
        signing, now_timestamp_10us, out_frame, out_frame_capacity,
        out_frame_length);
}

vp_result_t vp_mavlink_router_initialize(
    vp_mavlink_router_t *router,
    const vp_mavlink_router_config_t *config)
{
    if (router == NULL || config == NULL ||
        vp_mavlink_identity_validate(config->identity) != VP_RESULT_OK ||
        config->validate_and_authorize == NULL || config->handle_message == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(router, 0, sizeof(*router));
    router->config = *config;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_router_set_require_signed_messages(
    vp_mavlink_router_t *router,
    bool require_signed_messages)
{
    if (router == NULL || router->config.identity == NULL ||
        router->config.validate_and_authorize == NULL ||
        router->config.handle_message == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    router->require_signed_messages = require_signed_messages;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_router_set_setup_signing_handler(
    vp_mavlink_router_t *router,
    vp_mavlink_handler_fn handler)
{
    if (router == NULL || router->config.identity == NULL || handler == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    router->handle_setup_signing = handler;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_router_dispatch(vp_mavlink_router_t *router,
                                       const vp_mavlink_message_t *message,
                                       uint64_t now_us)
{
    vp_result_t result;
    uint8_t sequence_delta;

    if (router == NULL || message == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((message->version != 1U && message->version != 2U) ||
        (message->version == 1U && message->message_id > 255U) ||
        message->message_id > 0xFFFFFFU) {
        return VP_RESULT_DATA_INVALID;
    }
    if (message->message_id == VP_MAVLINK_MSG_ID_SETUP_SIGNING) {
        if (message->version != 2U || message->payload_length != 42U ||
            message->payload[0] != router->config.identity->local_system_id ||
            message->payload[1] !=
                router->config.identity->local_component_id) {
            return VP_RESULT_DATA_INVALID;
        }
        if (message->system_id != router->config.identity->gcs_system_id ||
            message->component_id !=
                router->config.identity->gcs_component_id ||
            router->handle_setup_signing == NULL) {
            return VP_RESULT_UNSUPPORTED;
        }
        /* This trusted provisioning hook owns its secure-link policy and must
         * not pass the key into the ordinary application message handler. */
        return router->handle_setup_signing(router->config.context, message);
    }
    if (router->require_signed_messages &&
        (message->version != 2U || !message->signature_verified)) {
        return VP_RESULT_UNSUPPORTED;
    }
    if (message->system_id != router->config.identity->gcs_system_id ||
        message->component_id != router->config.identity->gcs_component_id) {
        return VP_RESULT_UNSUPPORTED;
    }
    if (router->last_message_time_valid && now_us < router->last_valid_message_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    if (router->receive_sequence_valid) {
        sequence_delta = (uint8_t)(message->sequence - router->last_receive_sequence);
        if (sequence_delta > 1U && sequence_delta < 128U) {
            router->receive_sequence_gaps += (uint32_t)(sequence_delta - 1U);
        }
    }
    router->last_receive_sequence = message->sequence;
    router->receive_sequence_valid = true;
    router->last_valid_message_us = now_us;
    router->last_message_time_valid = true;
    if (message->message_id == VP_MAVLINK_MSG_ID_HEARTBEAT) {
        router->last_valid_heartbeat_us = now_us;
        router->last_heartbeat_time_valid = true;
    }

    result = router->config.validate_and_authorize(
        router->config.context, message,
        router->config.identity->local_system_id,
        router->config.identity->local_component_id);
    if (result != VP_RESULT_OK) {
        return result;
    }
    return router->config.handle_message(router->config.context, message);
}

vp_result_t vp_mavlink_router_get_link_status(
    const vp_mavlink_router_t *router,
    uint64_t now_us,
    vp_mavlink_link_status_t *out_status)
{
    if (router == NULL || out_status == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((router->last_message_time_valid && now_us < router->last_valid_message_us) ||
        (router->last_heartbeat_time_valid &&
         now_us < router->last_valid_heartbeat_us)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(out_status, 0, sizeof(*out_status));
    out_status->message_age_valid = router->last_message_time_valid;
    out_status->last_valid_message_us = router->last_valid_message_us;
    out_status->message_age_us = router->last_message_time_valid
        ? now_us - router->last_valid_message_us : 0U;
    out_status->heartbeat_age_valid = router->last_heartbeat_time_valid;
    out_status->last_valid_heartbeat_us = router->last_valid_heartbeat_us;
    out_status->heartbeat_age_us = router->last_heartbeat_time_valid
        ? now_us - router->last_valid_heartbeat_us : 0U;
    out_status->receive_sequence_gaps = router->receive_sequence_gaps;
    return VP_RESULT_OK;
}
