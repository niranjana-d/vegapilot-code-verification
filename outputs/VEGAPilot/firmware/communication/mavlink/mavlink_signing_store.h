#ifndef VEGAPILOT_MAVLINK_SIGNING_STORE_H
#define VEGAPILOT_MAVLINK_SIGNING_STORE_H

#include "mavlink_signing.h"

typedef vp_result_t (*vp_mavlink_signing_secure_load_fn)(
    void *context,
    uint8_t out_secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH],
    uint8_t *out_local_link_id,
    uint8_t *out_state_record,
    uint16_t state_capacity,
    uint16_t *out_state_length);

typedef vp_mavlink_signing_state_commit_fn
    vp_mavlink_signing_secure_commit_fn;

typedef vp_result_t (*vp_mavlink_signing_secure_provision_fn)(
    void *context,
    bool enabled,
    const uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH],
    uint8_t local_link_id,
    const uint8_t *state_record,
    uint16_t state_length);

/* Provisioning must atomically replace key plus checkpoint and leave the old
 * credentials intact on failure. When enabled is false, it receives an
 * all-zero key and NULL/zero-length state and must erase the credentials so a
 * later load reports NOT_READY. Never log key material. */
/* load must return one consistent, matching key/link/checkpoint set. The
 * platform must protect key confidentiality and state authenticity, commit
 * each record atomically, reject rollback to an older checkpoint, and provide
 * a bounded synchronous commit suitable for the non-flight-control caller. */
typedef struct {
    void *context;
    vp_mavlink_signing_secure_load_fn load;
    vp_mavlink_signing_secure_commit_fn commit_state;
    vp_mavlink_signing_secure_provision_fn provision;
} vp_mavlink_signing_secure_store_t;

/* Loads a provisioned key and restores its checkpoint into a candidate state.
 * When commit_state is present, the resulting context commits each accepted
 * receive timestamp and each signed transmit timestamp before exposing it.
 * The callback context must outlive the signing context.
 * out_signing is changed only after both operations succeed. Clear an existing
 * context before reusing its storage. */
vp_result_t vp_mavlink_signing_restore_secure(
    vp_mavlink_signing_t *out_signing,
    const vp_mavlink_signing_secure_store_t *store,
    uint64_t trusted_initial_timestamp_10us,
    bool trusted_initial_timestamp_valid);

/* Encodes and commits the current timestamp/replay checkpoint. */
vp_result_t vp_mavlink_signing_commit_secure_state(
    const vp_mavlink_signing_t *signing,
    const vp_mavlink_signing_secure_store_t *store);

#endif
