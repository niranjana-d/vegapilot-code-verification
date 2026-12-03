#ifndef VEGAPILOT_MAVLINK_SIGNING_H
#define VEGAPILOT_MAVLINK_SIGNING_H

#include "mavlink.h"

#define VP_MAVLINK_SIGNING_KEY_LENGTH 32U
#define VP_MAVLINK_SIGNING_MAX_PEERS 8U
#define VP_MAVLINK_SIGNING_MAX_TIMESTAMP 0xFFFFFFFFFFFFULL
#define VP_MAVLINK_SIGNING_FRESHNESS_WINDOW 6000000ULL
#define VP_MAVLINK_SIGNING_STATE_RECORD_SIZE 98U

typedef vp_result_t (*vp_mavlink_signing_state_commit_fn)(
    void *context,
    uint8_t local_link_id,
    const uint8_t *state_record,
    uint16_t state_length);

typedef struct {
    uint8_t system_id;
    uint8_t component_id;
    uint8_t link_id;
    uint64_t timestamp_10us;
    bool valid;
} vp_mavlink_signing_peer_t;

typedef struct vp_mavlink_signing {
    uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t local_link_id;
    uint64_t local_timestamp_10us;
    bool local_timestamp_valid;
    bool initialized;
    vp_mavlink_signing_peer_t peers[VP_MAVLINK_SIGNING_MAX_PEERS];
    uint32_t verified_signatures;
    uint32_t rejected_signatures;
    uint32_t replay_rejections;
    uint32_t persistence_failures;
    vp_mavlink_signing_state_commit_fn commit_state;
    void *commit_context;
} vp_mavlink_signing_t;

vp_result_t vp_mavlink_signing_initialize(
    vp_mavlink_signing_t *signing,
    const uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH],
    uint8_t local_link_id,
    uint64_t initial_timestamp_10us,
    bool initial_timestamp_valid);

/* Clears key and replay state; caller must serialize concurrent access. */
void vp_mavlink_signing_clear(vp_mavlink_signing_t *signing);

/* Installs a synchronous, bounded durable state commit. When configured,
 * successful receive verification and signing are committed before becoming
 * visible. Do not invoke it from a flight-control deadline task. */
vp_result_t vp_mavlink_signing_set_state_commit(
    vp_mavlink_signing_t *signing,
    vp_mavlink_signing_state_commit_fn commit_state,
    void *commit_context);

/* Encodes/restores local timestamp and replay state, never the secret key.
 * Restore only into a freshly initialized state before any verification. The
 * CRC detects accidental corruption only: callers must protect the record
 * with authenticated, anti-rollback storage for security use. */
vp_result_t vp_mavlink_signing_state_encode(
    const vp_mavlink_signing_t *signing,
    uint8_t *out_record,
    uint16_t out_capacity,
    uint16_t *out_length);
vp_result_t vp_mavlink_signing_state_restore(
    vp_mavlink_signing_t *signing,
    const uint8_t *record,
    uint16_t record_length);

/* Verifier callback accepted by vp_mavlink_parser_set_signature_verifier. */
vp_result_t vp_mavlink_signing_verify_frame(
    void *context,
    const uint8_t *packet,
    uint16_t packet_length,
    const uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH]);

/* Signs a MAVLink 2 packet whose signed incompatibility flag and CRC are set.
 * Timestamp is advanced monotonically from caller-supplied 10us time. */
vp_result_t vp_mavlink_signing_sign_frame(
    vp_mavlink_signing_t *signing,
    const uint8_t *packet,
    uint16_t packet_length,
    uint64_t now_timestamp_10us,
    uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH]);

#endif
