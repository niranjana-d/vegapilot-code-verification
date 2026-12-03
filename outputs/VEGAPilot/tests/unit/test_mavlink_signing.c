#include <assert.h>
#include <string.h>

#include "../../firmware/communication/mavlink/mavlink_signing.h"

static uint32_t dispatched_messages;

static vp_result_t crc_extra(void *context, uint32_t message_id,
                             uint8_t *out_crc_extra)
{
    (void)context;
    if (out_crc_extra == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (message_id != VP_MAVLINK_MSG_ID_HEARTBEAT) return VP_RESULT_UNSUPPORTED;
    *out_crc_extra = 50U;
    return VP_RESULT_OK;
}

static vp_result_t authorize(void *context, const vp_mavlink_message_t *message,
                             uint8_t local_system_id,
                             uint8_t local_component_id)
{
    (void)context;
    (void)message;
    (void)local_system_id;
    (void)local_component_id;
    return VP_RESULT_OK;
}

static vp_result_t handle(void *context, const vp_mavlink_message_t *message)
{
    (void)context;
    (void)message;
    dispatched_messages++;
    return VP_RESULT_OK;
}

static vp_mavlink_message_t parse_frame(vp_mavlink_parser_t *parser,
                                        const uint8_t *frame,
                                        uint16_t frame_length,
                                        vp_result_t expected_result)
{
    vp_mavlink_message_t message = {0};
    bool ready = false;
    uint16_t i;
    vp_result_t result = VP_RESULT_NOT_READY;
    for (i = 0U; i < frame_length; ++i) {
        result = vp_mavlink_parser_feed(parser, frame[i], &message, &ready);
    }
    assert(result == expected_result);
    assert(ready == (expected_result == VP_RESULT_OK));
    return message;
}

static void test_signing_known_vector_and_round_trip(void)
{
    uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    const uint8_t packet[] = {
        0xFDU, 1U, 1U, 0U, 9U, 2U, 3U, 0U, 0U, 0U, 0xA5U, 0x34U, 0x12U
    };
    const uint8_t expected_signature[6] = {0xF3U, 0x81U, 0x18U,
                                           0x07U, 0x19U, 0xA3U};
    const uint8_t expected_multiblock_signature[6] = {
        0x8AU, 0xE2U, 0xC0U, 0x3BU, 0xCFU, 0x01U
    };
    vp_mavlink_signing_t signer, verifier, restored;
    uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH];
    vp_mavlink_message_t source = {0}, decoded;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint8_t state_record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t frame_length = 0U;
    uint16_t state_length = 0U;
    vp_mavlink_parser_t parser;
    uint8_t i;

    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i) key[i] = i;
    assert(vp_mavlink_signing_initialize(&signer, key, 7U, 0U, false) ==
           VP_RESULT_OK);
    assert(vp_mavlink_signing_sign_frame(&signer, packet, sizeof(packet),
        0x010203040506ULL, signature) == VP_RESULT_OK);
    assert(memcmp(&signature[7], expected_signature,
                  sizeof(expected_signature)) == 0);
    {
        uint8_t long_packet[VP_MAVLINK_UNSIGNED_MAX_FRAME_LENGTH];
        memset(long_packet, 0, sizeof(long_packet));
        long_packet[0] = 0xFDU;
        long_packet[1] = VP_MAVLINK_MAX_PAYLOAD;
        long_packet[2] = VP_MAVLINK_INCOMPAT_FLAG_SIGNED;
        long_packet[4] = 0x33U;
        long_packet[5] = 2U;
        long_packet[6] = 3U;
        for (i = 0U; i < VP_MAVLINK_MAX_PAYLOAD; ++i)
            long_packet[10U + i] = i;
        long_packet[265] = 0x34U;
        long_packet[266] = 0x12U;
        assert(vp_mavlink_signing_initialize(&signer, key, 7U, 0U, false) ==
               VP_RESULT_OK);
        assert(vp_mavlink_signing_sign_frame(&signer, long_packet,
            sizeof(long_packet), 0x010203040506ULL, signature) == VP_RESULT_OK);
        assert(memcmp(&signature[7], expected_multiblock_signature,
                      sizeof(expected_multiblock_signature)) == 0);
    }

    memset(&source, 0, sizeof(source));
    source.version = 2U;
    source.sequence = 9U;
    source.system_id = 2U;
    source.component_id = 3U;
    source.message_id = VP_MAVLINK_MSG_ID_HEARTBEAT;
    source.payload_length = 1U;
    source.payload[0] = 0xA5U;
    assert(vp_mavlink_signing_initialize(&signer, key, 7U, 100U, true) ==
           VP_RESULT_OK);
    assert(vp_mavlink_encode_signed(&source, crc_extra, NULL, &signer,
        1000101U,
        frame, sizeof(frame), &frame_length) == VP_RESULT_OK);
    assert((frame[2] & VP_MAVLINK_INCOMPAT_FLAG_SIGNED) != 0U);
    assert(frame_length == 12U + 1U + VP_MAVLINK_SIGNATURE_LENGTH);

    assert(vp_mavlink_signing_initialize(&verifier, key, 1U, 100U, true) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) ==
           VP_RESULT_OK);
    (void)parse_frame(&parser, frame, frame_length, VP_RESULT_UNSUPPORTED);
    assert(parser.unsupported_frames == 1U);
    assert(vp_mavlink_parser_set_signature_verifier(
        &parser, vp_mavlink_signing_verify_frame, &verifier) == VP_RESULT_OK);
    decoded = parse_frame(&parser, frame, frame_length, VP_RESULT_OK);
    assert(decoded.signature_verified && decoded.system_id == 2U &&
           decoded.component_id == 3U && decoded.message_id == 0U &&
           decoded.payload_length == 1U && decoded.payload[0] == 0xA5U);
    assert(verifier.local_timestamp_valid &&
           verifier.local_timestamp_10us == 1000101U &&
           verifier.peers[0].timestamp_10us == 1000101U);
    (void)parse_frame(&parser, frame, frame_length, VP_RESULT_DATA_INVALID);
    assert(verifier.verified_signatures == 1U &&
           verifier.replay_rejections == 1U &&
           verifier.local_timestamp_10us == 1000101U);

    assert(vp_mavlink_signing_state_encode(&verifier, state_record,
        sizeof(state_record), &state_length) == VP_RESULT_OK);
    assert(state_length == VP_MAVLINK_SIGNING_STATE_RECORD_SIZE);
    assert(vp_mavlink_signing_state_restore(&verifier, state_record,
        state_length) == VP_RESULT_NOT_READY);
    assert(vp_mavlink_signing_initialize(&restored, key, 1U, 1000102U, true) ==
           VP_RESULT_OK);
    assert(vp_mavlink_signing_state_restore(&restored, state_record,
        state_length) == VP_RESULT_OK);
    assert(restored.local_timestamp_valid &&
           restored.local_timestamp_10us == 1000102U &&
           restored.peers[0].timestamp_10us == 1000101U);
    state_record[30] ^= 0x01U;
    assert(vp_mavlink_signing_state_restore(&restored, state_record,
        state_length) == VP_RESULT_DATA_INVALID);
    assert(restored.local_timestamp_10us == 1000102U &&
           restored.peers[0].timestamp_10us == 1000101U);
    state_record[30] ^= 0x01U;
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_set_signature_verifier(
        &parser, vp_mavlink_signing_verify_frame, &restored) == VP_RESULT_OK);
    (void)parse_frame(&parser, frame, frame_length, VP_RESULT_DATA_INVALID);
    assert(restored.replay_rejections == 1U &&
           restored.local_timestamp_10us == 1000102U);

    assert(vp_mavlink_signing_initialize(&verifier, key, 1U,
        7000102U, true) == VP_RESULT_OK);
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_set_signature_verifier(
        &parser, vp_mavlink_signing_verify_frame, &verifier) == VP_RESULT_OK);
    (void)parse_frame(&parser, frame, frame_length, VP_RESULT_DATA_INVALID);
    assert(verifier.replay_rejections == 1U &&
           verifier.verified_signatures == 0U);
    vp_mavlink_signing_clear(&signer);
    assert(!signer.initialized);
}

static void test_signed_only_router_policy_and_signature_rejection(void)
{
    const vp_mavlink_identity_t identity = {1U, 1U, 2U, 3U, 2U};
    const vp_mavlink_router_config_t config = {
        &identity, NULL, authorize, handle};
    uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH] = {0};
    vp_mavlink_signing_t signer, verifier;
    vp_mavlink_message_t source = {0}, decoded, unsigned_message = {0};
    vp_mavlink_parser_t parser;
    vp_mavlink_router_t router;
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    uint8_t i;

    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i) key[i] = (uint8_t)(i + 1U);
    source.version = 2U;
    source.system_id = 2U;
    source.component_id = 3U;
    source.message_id = VP_MAVLINK_MSG_ID_HEARTBEAT;
    source.payload_length = 1U;
    source.payload[0] = 1U;
    assert(vp_mavlink_signing_initialize(&signer, key, 4U, 0U, false) ==
           VP_RESULT_OK);
    assert(vp_mavlink_encode_signed(&source, crc_extra, NULL, &signer, 1U,
        frame, sizeof(frame), &frame_length) == VP_RESULT_OK);
    assert(vp_mavlink_signing_initialize(&verifier, key, 1U, 0U, false) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_set_signature_verifier(
        &parser, vp_mavlink_signing_verify_frame, &verifier) == VP_RESULT_OK);
    decoded = parse_frame(&parser, frame, frame_length, VP_RESULT_OK);

    assert(vp_mavlink_router_initialize(&router, &config) == VP_RESULT_OK);
    assert(vp_mavlink_router_set_require_signed_messages(&router, true) ==
           VP_RESULT_OK);
    unsigned_message.version = 2U;
    unsigned_message.system_id = 2U;
    unsigned_message.component_id = 3U;
    unsigned_message.message_id = VP_MAVLINK_MSG_ID_HEARTBEAT;
    assert(vp_mavlink_router_dispatch(&router, &unsigned_message, 1U) ==
           VP_RESULT_UNSUPPORTED);
    assert(dispatched_messages == 0U);
    assert(vp_mavlink_router_dispatch(&router, &decoded, 2U) == VP_RESULT_OK);
    assert(dispatched_messages == 1U);

    frame[frame_length - 1U] ^= 0x01U;
    assert(vp_mavlink_parser_initialize(&parser, crc_extra, NULL) ==
           VP_RESULT_OK);
    assert(vp_mavlink_parser_set_signature_verifier(
        &parser, vp_mavlink_signing_verify_frame, &verifier) == VP_RESULT_OK);
    (void)parse_frame(&parser, frame, frame_length, VP_RESULT_DATA_INVALID);
    assert(verifier.rejected_signatures == 1U &&
           verifier.verified_signatures == 1U &&
           verifier.local_timestamp_10us == 1U &&
           verifier.peers[0].timestamp_10us == 1U);
}

int main(void)
{
    test_signing_known_vector_and_round_trip();
    test_signed_only_router_policy_and_signature_rejection();
    return 0;
}
