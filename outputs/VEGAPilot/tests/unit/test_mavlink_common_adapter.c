#include <assert.h>
#include <string.h>

#include "mavlink_common_adapter.h"
#include "mavlink_signing.h"

int main(void)
{
    uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t frame[VP_MAVLINK_MAX_FRAME_LENGTH];
    uint16_t frame_length = 0U;
    uint16_t checksum_offset;
    uint8_t i;
    vp_mavlink_signing_t signer, verifier;
    vp_mavlink_message_t message = {0}, imported, before_failure;
    mavlink_message_t generated;

    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i) key[i] = i;
    message.version = 2U;
    message.sequence = 3U;
    message.system_id = 2U;
    message.component_id = 3U;
    message.message_id = VP_MAVLINK_MSG_ID_HEARTBEAT;
    message.payload_length = 2U;
    message.payload[0] = 0xA5U;
    message.payload[1] = 0x5AU;
    assert(vp_mavlink_signing_initialize(&signer, key, 7U, 100U, true) ==
           VP_RESULT_OK);
    assert(vp_mavlink_encode_signed(&message, vp_mavlink_common_crc_extra,
        NULL, &signer, 101U, frame, sizeof(frame), &frame_length) ==
        VP_RESULT_OK);
    assert(vp_mavlink_signing_initialize(&verifier, key, 1U, 100U, true) ==
           VP_RESULT_OK);

    memset(&generated, 0, sizeof(generated));
    generated.magic = MAVLINK_STX;
    generated.len = frame[1];
    generated.incompat_flags = frame[2];
    generated.compat_flags = frame[3];
    generated.seq = frame[4];
    generated.sysid = frame[5];
    generated.compid = frame[6];
    generated.msgid = (uint32_t)frame[7] | ((uint32_t)frame[8] << 8) |
                      ((uint32_t)frame[9] << 16);
    memcpy(_MAV_PAYLOAD_NON_CONST(&generated), &frame[10], generated.len);
    checksum_offset = (uint16_t)(10U + generated.len);
    generated.ck[0] = frame[checksum_offset];
    generated.ck[1] = frame[checksum_offset + 1U];
    memcpy(generated.signature, &frame[checksum_offset + 2U],
           VP_MAVLINK_SIGNATURE_LENGTH);

    memset(&imported, 0xCC, sizeof(imported));
    assert(vp_mavlink_common_import(&generated, &imported) ==
           VP_RESULT_UNSUPPORTED);
    assert(vp_mavlink_common_import_verified(&generated,
        vp_mavlink_signing_verify_frame, &verifier, &imported) ==
        VP_RESULT_OK);
    assert(imported.signature_verified && imported.system_id == 2U &&
           imported.component_id == 3U && imported.payload_length == 2U &&
           imported.payload[0] == 0xA5U && imported.payload[1] == 0x5AU);

    before_failure = imported;
    generated.ck[0] ^= 0x01U;
    assert(vp_mavlink_common_import_verified(&generated,
        vp_mavlink_signing_verify_frame, &verifier, &imported) ==
        VP_RESULT_DATA_INVALID);
    assert(memcmp(&imported, &before_failure, sizeof(imported)) == 0);
    generated.ck[0] ^= 0x01U;

    generated.signature[VP_MAVLINK_SIGNATURE_LENGTH - 1U] ^= 0x80U;
    assert(vp_mavlink_common_import_verified(&generated,
        vp_mavlink_signing_verify_frame, &verifier, &imported) ==
        VP_RESULT_DATA_INVALID);
    assert(memcmp(&imported, &before_failure, sizeof(imported)) == 0);
    return 0;
}
