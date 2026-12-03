#include <assert.h>
#include <string.h>

#include "../../firmware/communication/mavlink/mavlink_signing_setup.h"

typedef struct {
    bool enabled;
    uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t link_id;
    uint8_t record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t record_length;
    vp_result_t provision_result;
    uint32_t provision_calls;
    uint32_t commits;
} fake_store_t;

typedef struct {
    bool provisioning_link_and_vehicle_state_authorized;
    uint32_t authorization_calls;
} fake_authorization_t;

static vp_result_t fake_commit(void *context, uint8_t link_id,
                               const uint8_t *record, uint16_t length)
{
    fake_store_t *store = (fake_store_t *)context;
    if (store == NULL || record == NULL ||
        length != VP_MAVLINK_SIGNING_STATE_RECORD_SIZE ||
        !store->enabled || link_id != store->link_id)
        return VP_RESULT_INVALID_ARGUMENT;
    memcpy(store->record, record, length);
    store->record_length = length;
    store->commits++;
    return VP_RESULT_OK;
}

static vp_result_t fake_provision(
    void *context, bool enabled,
    const uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH], uint8_t link_id,
    const uint8_t *record, uint16_t length)
{
    fake_store_t *store = (fake_store_t *)context;
    uint8_t accumulated = 0U;
    uint8_t i;
    if (store == NULL || key == NULL) return VP_RESULT_INVALID_ARGUMENT;
    store->provision_calls++;
    if (store->provision_result != VP_RESULT_OK) return store->provision_result;
    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i)
        accumulated |= key[i];
    if (enabled) {
        if (accumulated == 0U || record == NULL ||
            length != VP_MAVLINK_SIGNING_STATE_RECORD_SIZE)
            return VP_RESULT_DATA_INVALID;
        memcpy(store->key, key, sizeof(store->key));
        memcpy(store->record, record, length);
        store->record_length = length;
        store->link_id = link_id;
        store->enabled = true;
    } else {
        if (accumulated != 0U || record != NULL || length != 0U)
            return VP_RESULT_DATA_INVALID;
        memset(store->key, 0, sizeof(store->key));
        memset(store->record, 0, sizeof(store->record));
        store->record_length = 0U;
        store->enabled = false;
    }
    return VP_RESULT_OK;
}

static vp_result_t authorize_setup(void *context, uint8_t source_system,
                                   uint8_t source_component,
                                   bool signature_verified)
{
    fake_authorization_t *authorization = (fake_authorization_t *)context;
    if (authorization == NULL) return VP_RESULT_INVALID_ARGUMENT;
    authorization->authorization_calls++;
    if (!authorization->provisioning_link_and_vehicle_state_authorized ||
        source_system != 2U || source_component != 3U || !signature_verified)
        return VP_RESULT_UNSUPPORTED;
    return VP_RESULT_OK;
}

static void write_timestamp(vp_mavlink_message_t *message, uint64_t timestamp)
{
    uint8_t i;
    for (i = 0U; i < 8U; ++i)
        message->payload[34U + i] = (uint8_t)(timestamp >> (8U * i));
}

int main(void)
{
    fake_store_t backing = {0};
    fake_authorization_t authorization = {0};
    vp_mavlink_signing_secure_store_t store = {
        &backing, NULL, fake_commit, fake_provision};
    vp_mavlink_signing_t active, unchanged;
    vp_mavlink_message_t message = {0};
    uint8_t old_key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t signed_packet[12] = {0xFDU, 0U, 1U};
    uint8_t signature[VP_MAVLINK_SIGNATURE_LENGTH];
    uint8_t i;

    memset(old_key, 0xA5, sizeof(old_key));
    assert(vp_mavlink_signing_initialize(&active, old_key, 9U, 77U, true) ==
           VP_RESULT_OK);
    unchanged = active;
    message.version = 2U;
    message.system_id = 2U;
    message.component_id = 3U;
    message.signature_verified = true;
    message.message_id = VP_MAVLINK_MSG_ID_SETUP_SIGNING;
    message.payload_length = 42U;
    message.payload[0] = 1U;
    message.payload[1] = 1U;
    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i)
        message.payload[2U + i] = (uint8_t)(i + 1U);
    write_timestamp(&message, 1234U);

    assert(vp_mavlink_signing_setup_handle(&message, 1U, 1U, 9U,
        &active, &store, authorize_setup, &authorization) ==
        VP_RESULT_UNSUPPORTED);
    assert(backing.provision_calls == 0U &&
           memcmp(&active, &unchanged, sizeof(active)) == 0);

    authorization.provisioning_link_and_vehicle_state_authorized = true;
    message.payload[0] = 0U;
    assert(vp_mavlink_signing_setup_handle(&message, 1U, 1U, 9U,
        &active, &store, authorize_setup, &authorization) ==
        VP_RESULT_DATA_INVALID);
    assert(backing.provision_calls == 0U);
    message.payload[0] = 1U;

    backing.provision_result = VP_RESULT_IO_ERROR;
    assert(vp_mavlink_signing_setup_handle(&message, 1U, 1U, 9U,
        &active, &store, authorize_setup, &authorization) == VP_RESULT_IO_ERROR);
    assert(memcmp(&active, &unchanged, sizeof(active)) == 0);
    backing.provision_result = VP_RESULT_OK;
    assert(vp_mavlink_signing_setup_handle(&message, 1U, 1U, 9U,
        &active, &store, authorize_setup, &authorization) == VP_RESULT_OK);
    assert(active.initialized && active.local_timestamp_10us == 1234U &&
           active.local_link_id == 9U && active.commit_state == fake_commit &&
           backing.enabled && backing.record_length ==
               VP_MAVLINK_SIGNING_STATE_RECORD_SIZE &&
           memcmp(active.secret_key, &message.payload[2],
                  VP_MAVLINK_SIGNING_KEY_LENGTH) == 0);
    assert(vp_mavlink_signing_sign_frame(&active, signed_packet,
        sizeof(signed_packet), 1234U, signature) == VP_RESULT_OK);
    assert(backing.commits == 1U && active.local_timestamp_10us == 1235U);

    memset(&message.payload[2], 0, VP_MAVLINK_SIGNING_KEY_LENGTH);
    write_timestamp(&message, 0U);
    assert(vp_mavlink_signing_setup_handle(&message, 1U, 1U, 9U,
        &active, &store, authorize_setup, &authorization) == VP_RESULT_OK);
    assert(!active.initialized && !backing.enabled &&
           backing.record_length == 0U);

    write_timestamp(&message, 1U);
    assert(vp_mavlink_signing_setup_handle(&message, 1U, 1U, 9U,
        &active, &store, authorize_setup, &authorization) ==
        VP_RESULT_DATA_INVALID);
    assert(!active.initialized && !backing.enabled);
    vp_mavlink_signing_clear(&active);
    vp_mavlink_signing_clear(&unchanged);
    memset(&backing, 0, sizeof(backing));
    memset(old_key, 0, sizeof(old_key));
    return 0;
}
