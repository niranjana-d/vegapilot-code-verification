#include "mavlink_signing_store.h"

#include <string.h>

static void clear_secret(uint8_t *secret, uint16_t length)
{
    volatile uint8_t *bytes = (volatile uint8_t *)secret;
    uint16_t i;
    for (i = 0U; i < length; ++i) bytes[i] = 0U;
}

vp_result_t vp_mavlink_signing_restore_secure(
    vp_mavlink_signing_t *out_signing,
    const vp_mavlink_signing_secure_store_t *store,
    uint64_t trusted_initial_timestamp_10us,
    bool trusted_initial_timestamp_valid)
{
    uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t local_link_id = 0U;
    uint8_t state_record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t state_length = 0U;
    vp_mavlink_signing_t candidate;
    vp_result_t result;

    if (out_signing == NULL || store == NULL || store->load == NULL ||
        store->commit_state == NULL ||
        trusted_initial_timestamp_10us > VP_MAVLINK_SIGNING_MAX_TIMESTAMP) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(secret_key, 0, sizeof(secret_key));
    memset(state_record, 0, sizeof(state_record));
    result = store->load(store->context, secret_key, &local_link_id,
        state_record, sizeof(state_record), &state_length);
    if (result != VP_RESULT_OK) {
        clear_secret(secret_key, sizeof(secret_key));
        memset(state_record, 0, sizeof(state_record));
        return result;
    }
    if (state_length != sizeof(state_record)) {
        clear_secret(secret_key, sizeof(secret_key));
        memset(state_record, 0, sizeof(state_record));
        return VP_RESULT_DATA_INVALID;
    }

    result = vp_mavlink_signing_initialize(&candidate, secret_key,
        local_link_id, trusted_initial_timestamp_10us,
        trusted_initial_timestamp_valid);
    clear_secret(secret_key, sizeof(secret_key));
    if (result != VP_RESULT_OK) {
        memset(state_record, 0, sizeof(state_record));
        return result;
    }
    result = vp_mavlink_signing_state_restore(&candidate, state_record,
                                               state_length);
    memset(state_record, 0, sizeof(state_record));
    if (result != VP_RESULT_OK) {
        vp_mavlink_signing_clear(&candidate);
        return result;
    }
    result = vp_mavlink_signing_set_state_commit(&candidate,
        store->commit_state, store->context);
    if (result != VP_RESULT_OK) {
        vp_mavlink_signing_clear(&candidate);
        return result;
    }
    /* Persist the merged trusted/checkpoint timestamp before activating the
     * verifier, so a reset cannot discard the high-water mark from startup. */
    result = vp_mavlink_signing_commit_secure_state(&candidate, store);
    if (result != VP_RESULT_OK) {
        vp_mavlink_signing_clear(&candidate);
        return result;
    }
    *out_signing = candidate;
    vp_mavlink_signing_clear(&candidate);
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_signing_commit_secure_state(
    const vp_mavlink_signing_t *signing,
    const vp_mavlink_signing_secure_store_t *store)
{
    uint8_t state_record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t state_length = 0U;
    vp_result_t result;
    if (signing == NULL || store == NULL || store->commit_state == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = vp_mavlink_signing_state_encode(signing, state_record,
        sizeof(state_record), &state_length);
    if (result == VP_RESULT_OK) {
        result = store->commit_state(store->context, signing->local_link_id,
                                     state_record, state_length);
    }
    memset(state_record, 0, sizeof(state_record));
    return result;
}
