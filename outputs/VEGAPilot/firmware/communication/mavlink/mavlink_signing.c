#include "mavlink_signing.h"

#include <stddef.h>
#include <string.h>

#define VP_SHA256_BLOCK_SIZE 64U
#define VP_SIGNING_STATE_PEER_OFFSET 14U
#define VP_SIGNING_STATE_PEER_SIZE 10U
#define VP_SIGNING_STATE_CRC_OFFSET 94U

typedef struct {
    uint32_t state[8];
    uint64_t bit_length;
    uint8_t block[VP_SHA256_BLOCK_SIZE];
    uint8_t block_length;
} vp_sha256_t;

static const uint32_t vp_sha256_k[64] = {
    0x428A2F98U, 0x71374491U, 0xB5C0FBCFU, 0xE9B5DBA5U,
    0x3956C25BU, 0x59F111F1U, 0x923F82A4U, 0xAB1C5ED5U,
    0xD807AA98U, 0x12835B01U, 0x243185BEU, 0x550C7DC3U,
    0x72BE5D74U, 0x80DEB1FEU, 0x9BDC06A7U, 0xC19BF174U,
    0xE49B69C1U, 0xEFBE4786U, 0x0FC19DC6U, 0x240CA1CCU,
    0x2DE92C6FU, 0x4A7484AAU, 0x5CB0A9DCU, 0x76F988DAU,
    0x983E5152U, 0xA831C66DU, 0xB00327C8U, 0xBF597FC7U,
    0xC6E00BF3U, 0xD5A79147U, 0x06CA6351U, 0x14292967U,
    0x27B70A85U, 0x2E1B2138U, 0x4D2C6DFCU, 0x53380D13U,
    0x650A7354U, 0x766A0ABBU, 0x81C2C92EU, 0x92722C85U,
    0xA2BFE8A1U, 0xA81A664BU, 0xC24B8B70U, 0xC76C51A3U,
    0xD192E819U, 0xD6990624U, 0xF40E3585U, 0x106AA070U,
    0x19A4C116U, 0x1E376C08U, 0x2748774CU, 0x34B0BCB5U,
    0x391C0CB3U, 0x4ED8AA4AU, 0x5B9CCA4FU, 0x682E6FF3U,
    0x748F82EEU, 0x78A5636FU, 0x84C87814U, 0x8CC70208U,
    0x90BEFFFAU, 0xA4506CEBU, 0xBEF9A3F7U, 0xC67178F2U
};

static uint32_t rotr32(uint32_t value, uint8_t amount)
{
    return (value >> amount) | (value << (32U - amount));
}

static void sha256_transform(vp_sha256_t *ctx, const uint8_t block[64])
{
    uint32_t w[64];
    uint32_t a, b, c, d, e, f, g, h;
    uint8_t i;
    for (i = 0U; i < 16U; ++i) {
        uint8_t j = (uint8_t)(i * 4U);
        w[i] = ((uint32_t)block[j] << 24) |
               ((uint32_t)block[j + 1U] << 16) |
               ((uint32_t)block[j + 2U] << 8) | block[j + 3U];
    }
    for (i = 16U; i < 64U; ++i) {
        uint32_t s0 = rotr32(w[i - 15U], 7U) ^ rotr32(w[i - 15U], 18U) ^
                      (w[i - 15U] >> 3);
        uint32_t s1 = rotr32(w[i - 2U], 17U) ^ rotr32(w[i - 2U], 19U) ^
                      (w[i - 2U] >> 10);
        w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
    }
    a = ctx->state[0]; b = ctx->state[1]; c = ctx->state[2]; d = ctx->state[3];
    e = ctx->state[4]; f = ctx->state[5]; g = ctx->state[6]; h = ctx->state[7];
    for (i = 0U; i < 64U; ++i) {
        uint32_t s1 = rotr32(e, 6U) ^ rotr32(e, 11U) ^ rotr32(e, 25U);
        uint32_t choice = (e & f) ^ ((~e) & g);
        uint32_t temp1 = h + s1 + choice + vp_sha256_k[i] + w[i];
        uint32_t s0 = rotr32(a, 2U) ^ rotr32(a, 13U) ^ rotr32(a, 22U);
        uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
        uint32_t temp2 = s0 + majority;
        h = g; g = f; f = e; e = d + temp1;
        d = c; c = b; b = a; a = temp1 + temp2;
    }
    ctx->state[0] += a; ctx->state[1] += b; ctx->state[2] += c;
    ctx->state[3] += d; ctx->state[4] += e; ctx->state[5] += f;
    ctx->state[6] += g; ctx->state[7] += h;
}

static void sha256_initialize(vp_sha256_t *ctx)
{
    static const uint32_t initial_state[8] = {
        0x6A09E667U, 0xBB67AE85U, 0x3C6EF372U, 0xA54FF53AU,
        0x510E527FU, 0x9B05688CU, 0x1F83D9ABU, 0x5BE0CD19U
    };
    memcpy(ctx->state, initial_state, sizeof(initial_state));
    ctx->bit_length = 0U;
    ctx->block_length = 0U;
}

static void sha256_update(vp_sha256_t *ctx, const uint8_t *data, size_t length)
{
    size_t i;
    for (i = 0U; i < length; ++i) {
        ctx->block[ctx->block_length++] = data[i];
        if (ctx->block_length == VP_SHA256_BLOCK_SIZE) {
            sha256_transform(ctx, ctx->block);
            ctx->bit_length += 512U;
            ctx->block_length = 0U;
        }
    }
}

static void sha256_finalize(vp_sha256_t *ctx, uint8_t digest[32])
{
    uint8_t i;
    ctx->bit_length += (uint64_t)ctx->block_length * 8U;
    ctx->block[ctx->block_length++] = 0x80U;
    if (ctx->block_length > 56U) {
        while (ctx->block_length < VP_SHA256_BLOCK_SIZE)
            ctx->block[ctx->block_length++] = 0U;
        sha256_transform(ctx, ctx->block);
        ctx->block_length = 0U;
    }
    while (ctx->block_length < 56U) ctx->block[ctx->block_length++] = 0U;
    for (i = 0U; i < 8U; ++i) {
        ctx->block[63U - i] = (uint8_t)(ctx->bit_length >> (i * 8U));
    }
    sha256_transform(ctx, ctx->block);
    for (i = 0U; i < 8U; ++i) {
        digest[i * 4U] = (uint8_t)(ctx->state[i] >> 24);
        digest[i * 4U + 1U] = (uint8_t)(ctx->state[i] >> 16);
        digest[i * 4U + 2U] = (uint8_t)(ctx->state[i] >> 8);
        digest[i * 4U + 3U] = (uint8_t)ctx->state[i];
    }
}

static void signing_digest(const uint8_t key[32], const uint8_t *packet,
                           uint16_t packet_length, const uint8_t sig_prefix[7],
                           uint8_t digest[32])
{
    vp_sha256_t ctx;
    sha256_initialize(&ctx);
    sha256_update(&ctx, key, VP_MAVLINK_SIGNING_KEY_LENGTH);
    sha256_update(&ctx, packet, packet_length);
    sha256_update(&ctx, sig_prefix, 7U);
    sha256_finalize(&ctx, digest);
    memset(&ctx, 0, sizeof(ctx));
}

static uint64_t read_timestamp(const uint8_t bytes[6])
{
    uint64_t value = 0U;
    uint8_t i;
    for (i = 0U; i < 6U; ++i) value |= (uint64_t)bytes[i] << (8U * i);
    return value;
}

static void write_timestamp(uint8_t bytes[6], uint64_t value)
{
    uint8_t i;
    for (i = 0U; i < 6U; ++i) bytes[i] = (uint8_t)(value >> (8U * i));
}

static uint32_t signing_state_crc32(const uint8_t *data, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint16_t index;
    uint8_t bit;
    for (index = 0U; index < length; ++index) {
        crc ^= data[index];
        for (bit = 0U; bit < 8U; ++bit) {
            const uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static void write_u32_le(uint8_t bytes[4], uint32_t value)
{
    bytes[0] = (uint8_t)value;
    bytes[1] = (uint8_t)(value >> 8);
    bytes[2] = (uint8_t)(value >> 16);
    bytes[3] = (uint8_t)(value >> 24);
}

static uint32_t read_u32_le(const uint8_t bytes[4])
{
    return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8) |
           ((uint32_t)bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
}

vp_result_t vp_mavlink_signing_state_encode(
    const vp_mavlink_signing_t *signing,
    uint8_t *out_record,
    uint16_t out_capacity,
    uint16_t *out_length)
{
    uint8_t peer_count = 0U;
    uint8_t i, j;
    if (out_length == NULL) return VP_RESULT_INVALID_ARGUMENT;
    *out_length = 0U;
    if (signing == NULL || !signing->initialized || out_record == NULL ||
        out_capacity < VP_MAVLINK_SIGNING_STATE_RECORD_SIZE) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if ((signing->local_timestamp_valid &&
         signing->local_timestamp_10us > VP_MAVLINK_SIGNING_MAX_TIMESTAMP) ||
        (!signing->local_timestamp_valid &&
         signing->local_timestamp_10us != 0U)) {
        return VP_RESULT_DATA_INVALID;
    }
    for (i = 0U; i < VP_MAVLINK_SIGNING_MAX_PEERS; ++i) {
        const vp_mavlink_signing_peer_t *peer = &signing->peers[i];
        if (!peer->valid) {
            if (peer->system_id != 0U || peer->component_id != 0U ||
                peer->link_id != 0U || peer->timestamp_10us != 0U) {
                return VP_RESULT_DATA_INVALID;
            }
            continue;
        }
        if (peer->system_id == 0U || peer->component_id == 0U ||
            peer->timestamp_10us > VP_MAVLINK_SIGNING_MAX_TIMESTAMP) {
            return VP_RESULT_DATA_INVALID;
        }
        for (j = 0U; j < i; ++j) {
            const vp_mavlink_signing_peer_t *previous = &signing->peers[j];
            if (previous->valid && previous->system_id == peer->system_id &&
                previous->component_id == peer->component_id &&
                previous->link_id == peer->link_id) {
                return VP_RESULT_DATA_INVALID;
            }
        }
        peer_count++;
    }

    memset(out_record, 0, VP_MAVLINK_SIGNING_STATE_RECORD_SIZE);
    out_record[0] = 'V'; out_record[1] = 'P';
    out_record[2] = 'S'; out_record[3] = 'G';
    out_record[4] = 1U;
    out_record[5] = signing->local_link_id;
    out_record[6] = signing->local_timestamp_valid ? 1U : 0U;
    if (signing->local_timestamp_valid)
        write_timestamp(&out_record[7], signing->local_timestamp_10us);
    out_record[13] = peer_count;
    for (i = 0U; i < VP_MAVLINK_SIGNING_MAX_PEERS; ++i) {
        const vp_mavlink_signing_peer_t *peer = &signing->peers[i];
        uint8_t *encoded = &out_record[VP_SIGNING_STATE_PEER_OFFSET +
                                        (i * VP_SIGNING_STATE_PEER_SIZE)];
        if (!peer->valid) continue;
        encoded[0] = 1U;
        encoded[1] = peer->system_id;
        encoded[2] = peer->component_id;
        encoded[3] = peer->link_id;
        write_timestamp(&encoded[4], peer->timestamp_10us);
    }
    write_u32_le(&out_record[VP_SIGNING_STATE_CRC_OFFSET],
        signing_state_crc32(out_record, VP_SIGNING_STATE_CRC_OFFSET));
    *out_length = VP_MAVLINK_SIGNING_STATE_RECORD_SIZE;
    return VP_RESULT_OK;
}

static vp_result_t signing_commit_candidate(
    const vp_mavlink_signing_t *current,
    const vp_mavlink_signing_t *candidate)
{
    uint8_t record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t record_length = 0U;
    vp_result_t result;
    if (current->commit_state == NULL) return VP_RESULT_OK;
    result = vp_mavlink_signing_state_encode(candidate, record,
        sizeof(record), &record_length);
    if (result == VP_RESULT_OK) {
        result = current->commit_state(current->commit_context,
            candidate->local_link_id, record, record_length);
    }
    memset(record, 0, sizeof(record));
    return result;
}

vp_result_t vp_mavlink_signing_state_restore(
    vp_mavlink_signing_t *signing,
    const uint8_t *record,
    uint16_t record_length)
{
    vp_mavlink_signing_peer_t candidate_peers[VP_MAVLINK_SIGNING_MAX_PEERS];
    uint64_t local_timestamp;
    uint8_t peer_count = 0U;
    uint8_t i, j;
    bool local_timestamp_valid;
    if (signing == NULL || !signing->initialized || record == NULL ||
        record_length != VP_MAVLINK_SIGNING_STATE_RECORD_SIZE) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (signing->verified_signatures != 0U ||
        signing->rejected_signatures != 0U ||
        signing->replay_rejections != 0U) {
        return VP_RESULT_NOT_READY;
    }
    for (i = 0U; i < VP_MAVLINK_SIGNING_MAX_PEERS; ++i) {
        if (signing->peers[i].valid) return VP_RESULT_NOT_READY;
    }
    if (record[0] != 'V' || record[1] != 'P' || record[2] != 'S' ||
        record[3] != 'G' || record[4] != 1U ||
        record[5] != signing->local_link_id || record[6] > 1U ||
        record[13] > VP_MAVLINK_SIGNING_MAX_PEERS ||
        read_u32_le(&record[VP_SIGNING_STATE_CRC_OFFSET]) !=
            signing_state_crc32(record, VP_SIGNING_STATE_CRC_OFFSET)) {
        return VP_RESULT_DATA_INVALID;
    }
    local_timestamp_valid = record[6] != 0U;
    local_timestamp = read_timestamp(&record[7]);
    if ((!local_timestamp_valid && local_timestamp != 0U)) {
        return VP_RESULT_DATA_INVALID;
    }
    if (signing->local_timestamp_valid &&
        (!local_timestamp_valid ||
         local_timestamp < signing->local_timestamp_10us)) {
        local_timestamp = signing->local_timestamp_10us;
        local_timestamp_valid = true;
    }

    memset(candidate_peers, 0, sizeof(candidate_peers));
    for (i = 0U; i < VP_MAVLINK_SIGNING_MAX_PEERS; ++i) {
        const uint8_t *encoded = &record[VP_SIGNING_STATE_PEER_OFFSET +
                                          (i * VP_SIGNING_STATE_PEER_SIZE)];
        vp_mavlink_signing_peer_t *peer = &candidate_peers[i];
        if (encoded[0] > 1U) return VP_RESULT_DATA_INVALID;
        if (encoded[0] == 0U) {
            for (j = 1U; j < VP_SIGNING_STATE_PEER_SIZE; ++j) {
                if (encoded[j] != 0U) return VP_RESULT_DATA_INVALID;
            }
            continue;
        }
        peer->system_id = encoded[1];
        peer->component_id = encoded[2];
        peer->link_id = encoded[3];
        peer->timestamp_10us = read_timestamp(&encoded[4]);
        peer->valid = true;
        if (peer->system_id == 0U || peer->component_id == 0U) {
            return VP_RESULT_DATA_INVALID;
        }
        for (j = 0U; j < i; ++j) {
            const vp_mavlink_signing_peer_t *previous = &candidate_peers[j];
            if (previous->valid && previous->system_id == peer->system_id &&
                previous->component_id == peer->component_id &&
                previous->link_id == peer->link_id) {
                return VP_RESULT_DATA_INVALID;
            }
        }
        peer_count++;
    }
    if (peer_count != record[13]) return VP_RESULT_DATA_INVALID;

    memcpy(signing->peers, candidate_peers, sizeof(candidate_peers));
    signing->local_timestamp_10us = local_timestamp;
    signing->local_timestamp_valid = local_timestamp_valid;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_signing_initialize(
    vp_mavlink_signing_t *signing,
    const uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH],
    uint8_t local_link_id,
    uint64_t initial_timestamp_10us,
    bool initial_timestamp_valid)
{
    uint8_t key_copy[VP_MAVLINK_SIGNING_KEY_LENGTH];
    if (signing == NULL || secret_key == NULL ||
        initial_timestamp_10us > VP_MAVLINK_SIGNING_MAX_TIMESTAMP) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memcpy(key_copy, secret_key, sizeof(key_copy));
    memset(signing, 0, sizeof(*signing));
    memcpy(signing->secret_key, key_copy, sizeof(key_copy));
    memset(key_copy, 0, sizeof(key_copy));
    signing->local_link_id = local_link_id;
    signing->local_timestamp_10us = initial_timestamp_valid
        ? initial_timestamp_10us : 0U;
    signing->local_timestamp_valid = initial_timestamp_valid;
    signing->initialized = true;
    return VP_RESULT_OK;
}

void vp_mavlink_signing_clear(vp_mavlink_signing_t *signing)
{
    volatile uint8_t *bytes;
    size_t length;
    if (signing == NULL) return;
    bytes = (volatile uint8_t *)signing;
    for (length = 0U; length < sizeof(*signing); ++length) bytes[length] = 0U;
}

vp_result_t vp_mavlink_signing_set_state_commit(
    vp_mavlink_signing_t *signing,
    vp_mavlink_signing_state_commit_fn commit_state,
    void *commit_context)
{
    if (signing == NULL || !signing->initialized)
        return VP_RESULT_INVALID_ARGUMENT;
    signing->commit_state = commit_state;
    signing->commit_context = commit_state == NULL ? NULL : commit_context;
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_signing_sign_frame(
    vp_mavlink_signing_t *signing,
    const uint8_t *packet,
    uint16_t packet_length,
    uint64_t now_timestamp_10us,
    uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH])
{
    uint64_t timestamp;
    uint8_t digest[32];
    vp_mavlink_signing_t candidate;
    vp_result_t result;
    if (signing == NULL || !signing->initialized || packet == NULL ||
        signature == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (packet_length < 12U || packet_length > VP_MAVLINK_MAX_FRAME_LENGTH ||
        packet[0] != 0xFDU || (packet[2] & 0x01U) == 0U ||
        (packet[2] & 0xFEU) != 0U ||
        packet_length != (uint16_t)(12U + packet[1]) ||
        now_timestamp_10us > VP_MAVLINK_SIGNING_MAX_TIMESTAMP) {
        return VP_RESULT_DATA_INVALID;
    }
    timestamp = now_timestamp_10us;
    if (signing->local_timestamp_valid) {
        if (signing->local_timestamp_10us >= VP_MAVLINK_SIGNING_MAX_TIMESTAMP)
            return VP_RESULT_UNSUPPORTED;
        if (timestamp <= signing->local_timestamp_10us)
            timestamp = signing->local_timestamp_10us + 1U;
    }
    if (timestamp > VP_MAVLINK_SIGNING_MAX_TIMESTAMP)
        return VP_RESULT_UNSUPPORTED;
    signature[0] = signing->local_link_id;
    write_timestamp(&signature[1], timestamp);
    signing_digest(signing->secret_key, packet, packet_length, signature, digest);
    memcpy(&signature[7], digest, 6U);
    memset(digest, 0, sizeof(digest));
    candidate = *signing;
    candidate.local_timestamp_10us = timestamp;
    candidate.local_timestamp_valid = true;
    result = signing_commit_candidate(signing, &candidate);
    if (result != VP_RESULT_OK) {
        signing->persistence_failures++;
        memset(signature, 0, VP_MAVLINK_SIGNATURE_LENGTH);
        vp_mavlink_signing_clear(&candidate);
        return result;
    }
    *signing = candidate;
    vp_mavlink_signing_clear(&candidate);
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_signing_verify_frame(
    void *context,
    const uint8_t *packet,
    uint16_t packet_length,
    const uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH])
{
    vp_mavlink_signing_t *signing = (vp_mavlink_signing_t *)context;
    vp_mavlink_signing_peer_t *peer = NULL;
    vp_mavlink_signing_peer_t *free_peer = NULL;
    vp_mavlink_signing_t candidate;
    uint64_t timestamp;
    uint8_t digest[32];
    uint8_t difference = 0U;
    uint8_t i, peer_index;
    vp_result_t result = VP_RESULT_DATA_INVALID;

    if (signing == NULL || !signing->initialized || packet == NULL ||
        signature == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (packet_length < 12U || packet_length > VP_MAVLINK_MAX_FRAME_LENGTH ||
        packet[0] != 0xFDU || (packet[2] & 0x01U) == 0U ||
        (packet[2] & 0xFEU) != 0U ||
        packet_length != (uint16_t)(12U + packet[1]) ||
        packet[5] == 0U || packet[6] == 0U) {
        signing->rejected_signatures++;
        return VP_RESULT_DATA_INVALID;
    }
    timestamp = read_timestamp(&signature[1]);
    signing_digest(signing->secret_key, packet, packet_length, signature,
                   digest);
    for (i = 0U; i < 6U; ++i) difference |= digest[i] ^ signature[7U + i];
    memset(digest, 0, sizeof(digest));
    if (difference != 0U) {
        signing->rejected_signatures++;
        return VP_RESULT_DATA_INVALID;
    }

    for (i = 0U; i < VP_MAVLINK_SIGNING_MAX_PEERS; ++i) {
        vp_mavlink_signing_peer_t *candidate = &signing->peers[i];
        if (!candidate->valid) {
            if (free_peer == NULL) free_peer = candidate;
        } else if (candidate->system_id == packet[5] &&
                   candidate->component_id == packet[6] &&
                   candidate->link_id == signature[0]) {
            peer = candidate;
            break;
        }
    }
    if (peer != NULL && timestamp <= peer->timestamp_10us) {
        signing->replay_rejections++;
        signing->rejected_signatures++;
        return VP_RESULT_DATA_INVALID;
    }
    if (peer == NULL && free_peer == NULL) {
        signing->rejected_signatures++;
        return VP_RESULT_NOT_READY;
    }
    if (signing->local_timestamp_valid &&
        timestamp < signing->local_timestamp_10us &&
        signing->local_timestamp_10us - timestamp >
            VP_MAVLINK_SIGNING_FRESHNESS_WINDOW) {
        signing->replay_rejections++;
        signing->rejected_signatures++;
        return VP_RESULT_DATA_INVALID;
    }

    if (peer == NULL) peer = free_peer;
    peer_index = (uint8_t)(peer - signing->peers);
    candidate = *signing;
    candidate.peers[peer_index].system_id = packet[5];
    candidate.peers[peer_index].component_id = packet[6];
    candidate.peers[peer_index].link_id = signature[0];
    candidate.peers[peer_index].timestamp_10us = timestamp;
    candidate.peers[peer_index].valid = true;
    /* MAVLink signing uses the newest authenticated timestamp as the local
     * high-water mark as well as tracking each peer stream independently. */
    if (!candidate.local_timestamp_valid ||
        timestamp > candidate.local_timestamp_10us) {
        candidate.local_timestamp_10us = timestamp;
        candidate.local_timestamp_valid = true;
    }
    candidate.verified_signatures++;
    result = signing_commit_candidate(signing, &candidate);
    if (result != VP_RESULT_OK) {
        signing->persistence_failures++;
        vp_mavlink_signing_clear(&candidate);
        return result;
    }
    *signing = candidate;
    vp_mavlink_signing_clear(&candidate);
    return VP_RESULT_OK;
}
