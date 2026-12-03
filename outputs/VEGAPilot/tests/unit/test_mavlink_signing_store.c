#include <assert.h>
#include <string.h>

#include "mavlink_signing_store.h"

typedef struct {
    uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t link_id;
    uint8_t record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t record_length;
    vp_result_t load_result;
    vp_result_t commit_result;
    uint32_t loads;
    uint32_t commits;
} fake_secure_store_t;

static vp_result_t fake_load(void *context,
                             uint8_t out_secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH],
                             uint8_t *out_link_id,
                             uint8_t *out_state_record,
                             uint16_t state_capacity,
                             uint16_t *out_state_length)
{
    fake_secure_store_t *store = (fake_secure_store_t *)context;
    if (store == NULL || out_secret_key == NULL || out_link_id == NULL ||
        out_state_record == NULL || out_state_length == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    store->loads++;
    if (store->load_result != VP_RESULT_OK) return store->load_result;
    if (store->record_length == 0U || store->record_length > state_capacity)
        return VP_RESULT_DATA_INVALID;
    memcpy(out_secret_key, store->secret_key, sizeof(store->secret_key));
    *out_link_id = store->link_id;
    memcpy(out_state_record, store->record, store->record_length);
    *out_state_length = store->record_length;
    return VP_RESULT_OK;
}

static vp_result_t fake_commit(void *context,
                               uint8_t local_link_id,
                               const uint8_t *state_record,
                               uint16_t state_length)
{
    fake_secure_store_t *store = (fake_secure_store_t *)context;
    if (store == NULL || state_record == NULL ||
        state_length != VP_MAVLINK_SIGNING_STATE_RECORD_SIZE ||
        local_link_id != store->link_id) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    store->commits++;
    if (store->commit_result != VP_RESULT_OK) return store->commit_result;
    memcpy(store->record, state_record, state_length);
    store->record_length = state_length;
    return VP_RESULT_OK;
}

int main(void)
{
    fake_secure_store_t backing = {0};
    vp_mavlink_signing_secure_store_t store = {
        &backing, fake_load, fake_commit, NULL};
    vp_mavlink_signing_secure_store_t load_only_store = {
        &backing, fake_load, NULL, NULL};
    vp_mavlink_signing_t current, restored, unchanged, unchanged_snapshot;
    uint8_t packet[12] = {0xFDU, 0U, 1U};
    uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH];
    uint64_t prior_timestamp;
    uint8_t i;

    backing.link_id = 7U;
    backing.load_result = VP_RESULT_OK;
    backing.commit_result = VP_RESULT_OK;
    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i)
        backing.secret_key[i] = (uint8_t)(i + 1U);

    assert(vp_mavlink_signing_initialize(&current, backing.secret_key,
        backing.link_id, 500U, true) == VP_RESULT_OK);
    current.peers[0].system_id = 2U;
    current.peers[0].component_id = 3U;
    current.peers[0].link_id = 4U;
    current.peers[0].timestamp_10us = 800U;
    current.peers[0].valid = true;
    assert(vp_mavlink_signing_commit_secure_state(&current, &store) ==
           VP_RESULT_OK);
    assert(backing.commits == 1U &&
           backing.record_length == VP_MAVLINK_SIGNING_STATE_RECORD_SIZE);

    memset(&restored, 0xA5, sizeof(restored));
    unchanged = restored;
    unchanged_snapshot = unchanged;
    assert(vp_mavlink_signing_restore_secure(&restored, &load_only_store,
        600U, true) == VP_RESULT_INVALID_ARGUMENT);
    assert(memcmp(&restored, &unchanged, sizeof(restored)) == 0);
    backing.record[30] ^= 0x01U;
    assert(vp_mavlink_signing_restore_secure(&restored, &store, 600U, true) ==
           VP_RESULT_DATA_INVALID);
    assert(memcmp(&restored, &unchanged, sizeof(restored)) == 0);
    backing.record[30] ^= 0x01U;

    assert(vp_mavlink_signing_restore_secure(&restored, &store, 600U, true) ==
           VP_RESULT_OK);
    assert(restored.initialized && restored.local_link_id == 7U &&
           restored.local_timestamp_10us == 600U &&
           restored.peers[0].valid &&
           restored.peers[0].timestamp_10us == 800U &&
           memcmp(restored.secret_key, backing.secret_key,
                  sizeof(backing.secret_key)) == 0);
    assert(backing.loads == 2U && backing.commits == 2U);

    backing.commit_result = VP_RESULT_IO_ERROR;
    assert(vp_mavlink_signing_restore_secure(&unchanged, &store, 600U, true) ==
           VP_RESULT_IO_ERROR);
    assert(memcmp(&unchanged, &unchanged_snapshot, sizeof(unchanged)) == 0);
    assert(backing.commits == 3U);
    assert(vp_mavlink_signing_commit_secure_state(&restored, &store) ==
           VP_RESULT_IO_ERROR);
    assert(backing.commits == 4U);
    backing.commit_result = VP_RESULT_OK;
    assert(vp_mavlink_signing_sign_frame(&restored, packet, sizeof(packet),
        700U, signature) == VP_RESULT_OK);
    assert(backing.commits == 5U && restored.local_timestamp_10us == 700U);
    backing.commit_result = VP_RESULT_IO_ERROR;
    assert(vp_mavlink_signing_sign_frame(&restored, packet, sizeof(packet),
        701U, signature) == VP_RESULT_IO_ERROR);
    assert(backing.commits == 6U && restored.local_timestamp_10us == 700U &&
           restored.persistence_failures == 1U);
    for (i = 0U; i < sizeof(signature); ++i) assert(signature[i] == 0U);
    packet[5] = 2U;
    packet[6] = 3U;
    assert(vp_mavlink_signing_sign_frame(&current, packet, sizeof(packet),
        900U, signature) == VP_RESULT_OK);
    prior_timestamp = restored.local_timestamp_10us;
    backing.commit_result = VP_RESULT_IO_ERROR;
    assert(vp_mavlink_signing_verify_frame(&restored, packet, sizeof(packet),
        signature) == VP_RESULT_IO_ERROR);
    assert(backing.commits == 7U &&
           restored.local_timestamp_10us == prior_timestamp &&
           !restored.peers[0].valid && restored.verified_signatures == 0U);
    backing.commit_result = VP_RESULT_OK;
    assert(vp_mavlink_signing_verify_frame(&restored, packet, sizeof(packet),
        signature) == VP_RESULT_OK);
    assert(backing.commits == 8U && restored.local_timestamp_10us == 900U &&
           restored.peers[0].timestamp_10us == 900U &&
           restored.verified_signatures == 1U);
    backing.load_result = VP_RESULT_NOT_READY;
    assert(vp_mavlink_signing_restore_secure(&restored, &store, 600U, true) ==
           VP_RESULT_NOT_READY);
    assert(restored.local_link_id == 7U &&
           restored.local_timestamp_10us == 900U &&
           restored.peers[0].timestamp_10us == 900U);

    vp_mavlink_signing_clear(&current);
    vp_mavlink_signing_clear(&restored);
    vp_mavlink_signing_clear(&unchanged);
    memset(&backing, 0, sizeof(backing));
    return 0;
}
