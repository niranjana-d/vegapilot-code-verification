#include "mavlink_signing_setup.h"

#include <string.h>

#define VP_SETUP_SIGNING_PAYLOAD_LENGTH 42U
#define VP_SETUP_SIGNING_KEY_OFFSET 2U
#define VP_SETUP_SIGNING_TIMESTAMP_OFFSET 34U

static uint64_t read_u64_le(const uint8_t bytes[8])
{
    uint64_t value = 0U;
    uint8_t i;
    for (i = 0U; i < 8U; ++i)
        value |= (uint64_t)bytes[i] << (8U * i);
    return value;
}

static bool key_is_zero(const uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH])
{
    uint8_t value = 0U;
    uint8_t i;
    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i) value |= key[i];
    return value == 0U;
}

static void clear_key(uint8_t key[VP_MAVLINK_SIGNING_KEY_LENGTH])
{
    volatile uint8_t *bytes = key;
    uint8_t i;
    for (i = 0U; i < VP_MAVLINK_SIGNING_KEY_LENGTH; ++i) bytes[i] = 0U;
}

vp_result_t vp_mavlink_signing_setup_handle(
    const vp_mavlink_message_t *message,
    uint8_t local_system_id,
    uint8_t local_component_id,
    uint8_t local_link_id,
    vp_mavlink_signing_t *active_signing,
    const vp_mavlink_signing_secure_store_t *secure_store,
    vp_mavlink_signing_setup_authorize_fn authorize,
    void *authorize_context)
{
    uint8_t secret_key[VP_MAVLINK_SIGNING_KEY_LENGTH];
    uint8_t state_record[VP_MAVLINK_SIGNING_STATE_RECORD_SIZE];
    uint16_t state_length = 0U;
    uint64_t initial_timestamp;
    bool enabled;
    vp_mavlink_signing_t candidate;
    vp_result_t result;

    if (message == NULL || active_signing == NULL || secure_store == NULL ||
        secure_store->provision == NULL || secure_store->commit_state == NULL ||
        authorize == NULL || local_system_id == 0U ||
        local_component_id == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (message->version != 2U ||
        message->message_id != VP_MAVLINK_MSG_ID_SETUP_SIGNING ||
        message->payload_length != VP_SETUP_SIGNING_PAYLOAD_LENGTH ||
        message->system_id == 0U || message->component_id == 0U ||
        message->payload[0] != local_system_id ||
        message->payload[1] != local_component_id) {
        return VP_RESULT_DATA_INVALID;
    }
    result = authorize(authorize_context, message->system_id,
        message->component_id, message->signature_verified);
    if (result != VP_RESULT_OK) return result;

    memcpy(secret_key, &message->payload[VP_SETUP_SIGNING_KEY_OFFSET],
           sizeof(secret_key));
    initial_timestamp = read_u64_le(
        &message->payload[VP_SETUP_SIGNING_TIMESTAMP_OFFSET]);
    enabled = !key_is_zero(secret_key);
    if ((!enabled && initial_timestamp != 0U) ||
        initial_timestamp > VP_MAVLINK_SIGNING_MAX_TIMESTAMP) {
        clear_key(secret_key);
        return VP_RESULT_DATA_INVALID;
    }

    memset(state_record, 0, sizeof(state_record));
    memset(&candidate, 0, sizeof(candidate));
    if (enabled) {
        result = vp_mavlink_signing_initialize(&candidate, secret_key,
            local_link_id, initial_timestamp, true);
        if (result == VP_RESULT_OK)
            result = vp_mavlink_signing_set_state_commit(&candidate,
                secure_store->commit_state, secure_store->context);
        if (result == VP_RESULT_OK)
            result = vp_mavlink_signing_state_encode(&candidate, state_record,
                sizeof(state_record), &state_length);
        if (result != VP_RESULT_OK) {
            clear_key(secret_key);
            vp_mavlink_signing_clear(&candidate);
            memset(state_record, 0, sizeof(state_record));
            return result;
        }
    }

    result = secure_store->provision(secure_store->context, enabled,
        secret_key, local_link_id, enabled ? state_record : NULL, state_length);
    clear_key(secret_key);
    memset(state_record, 0, sizeof(state_record));
    if (result != VP_RESULT_OK) {
        vp_mavlink_signing_clear(&candidate);
        return result;
    }
    if (enabled) {
        vp_mavlink_signing_clear(active_signing);
        *active_signing = candidate;
        vp_mavlink_signing_clear(&candidate);
    } else {
        vp_mavlink_signing_clear(active_signing);
    }
    return VP_RESULT_OK;
}
