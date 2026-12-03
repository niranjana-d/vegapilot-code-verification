#include "vp_nvs_store.h"

#include <assert.h>
#include <string.h>

#define MOCK_BLOB_CAPACITY 400U
#define MOCK_ENTRY_COUNT 8U

typedef struct {
    char key[16];
    uint8_t data[MOCK_BLOB_CAPACITY];
    size_t length;
    bool valid;
} mock_entry_t;

static mock_entry_t durable[MOCK_ENTRY_COUNT];
static mock_entry_t pending;
static bool pending_valid;
static bool fail_init;
static bool fail_commit;

static mock_entry_t *find_entry(mock_entry_t *entries, const char *key)
{
    unsigned i;
    for (i = 0U; i < MOCK_ENTRY_COUNT; ++i) {
        if (entries[i].valid && strcmp(entries[i].key, key) == 0)
            return &entries[i];
    }
    return NULL;
}

static mock_entry_t *find_free_entry(mock_entry_t *entries)
{
    unsigned i;
    for (i = 0U; i < MOCK_ENTRY_COUNT; ++i) {
        if (!entries[i].valid) return &entries[i];
    }
    return NULL;
}

esp_err_t nvs_flash_init(void)
{
    return fail_init ? ESP_ERR_NVS_NO_FREE_PAGES : ESP_OK;
}

esp_err_t nvs_open(const char *name, int open_mode, nvs_handle_t *out_handle)
{
    assert(strcmp(name, "vegapilot") == 0);
    assert(open_mode == NVS_READWRITE);
    assert(out_handle != NULL);
    *out_handle = 1U;
    return ESP_OK;
}

void nvs_close(nvs_handle_t handle)
{
    assert(handle == 1U);
}

esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *out_value,
                       size_t *length)
{
    mock_entry_t *entry;
    assert(handle == 1U);
    assert(length != NULL);
    entry = find_entry(durable, key);
    if (entry == NULL) return ESP_ERR_NVS_NOT_FOUND;
    if (out_value == NULL) {
        *length = entry->length;
        return ESP_OK;
    }
    if (*length < entry->length) return ESP_ERR_NVS_INVALID_LENGTH;
    memcpy(out_value, entry->data, entry->length);
    *length = entry->length;
    return ESP_OK;
}

esp_err_t nvs_set_blob(nvs_handle_t handle, const char *key,
                       const void *value, size_t length)
{
    mock_entry_t *entry;
    assert(handle == 1U);
    assert(value != NULL);
    if (length > MOCK_BLOB_CAPACITY) return ESP_FAIL;
    entry = find_entry(durable, key);
    if (entry == NULL) entry = find_free_entry(durable);
    if (entry == NULL) return ESP_FAIL;
    memset(&pending, 0, sizeof(pending));
    (void)strncpy(pending.key, key, sizeof(pending.key) - 1U);
    memcpy(pending.data, value, length);
    pending.length = length;
    pending.valid = true;
    pending_valid = true;
    return ESP_OK;
}

esp_err_t nvs_commit(nvs_handle_t handle)
{
    mock_entry_t *entry;
    assert(handle == 1U);
    if (fail_commit) return ESP_FAIL;
    if (!pending_valid) return ESP_FAIL;
    entry = find_entry(durable, pending.key);
    if (entry == NULL) entry = find_free_entry(durable);
    if (entry == NULL) return ESP_FAIL;
    *entry = pending;
    pending_valid = false;
    return ESP_OK;
}

static void test_open_and_storage_roundtrips(void)
{
    vp_esp32_nvs_store_t store;
    vp_parameter_storage_t parameters;
    vp_mission_storage_t mission;
    vp_calibration_storage_t calibration;
    const uint8_t expected[] = {1U, 2U, 3U, 4U, 5U};
    uint8_t actual[8];
    uint16_t length = 0U;

    memset(durable, 0, sizeof(durable));
    memset(&pending, 0, sizeof(pending));
    pending_valid = false;
    fail_init = false;
    fail_commit = false;
    vp_esp32_nvs_store_init(&store);
    assert(vp_esp32_nvs_store_open(&store) == VP_RESULT_OK);
    parameters = vp_esp32_nvs_parameter_storage(&store);
    mission = vp_esp32_nvs_mission_storage(&store);
    calibration = vp_esp32_nvs_calibration_storage(&store);

    assert(parameters.read(parameters.context, actual, sizeof(actual), &length)
           == VP_RESULT_NOT_READY);
    assert(parameters.write(parameters.context, expected, sizeof(expected))
           == VP_RESULT_OK);
    assert(parameters.read(parameters.context, actual, sizeof(actual), &length)
           == VP_RESULT_OK);
    assert(length == sizeof(expected));
    assert(memcmp(actual, expected, sizeof(expected)) == 0);
    assert(parameters.read(parameters.context, actual, 2U, &length)
           == VP_RESULT_INVALID_ARGUMENT);

    assert(mission.write(mission.context, expected, sizeof(expected))
           == VP_RESULT_OK);
    assert(calibration.write(calibration.context,
                             VP_CALIBRATION_STORE_ACCELEROMETER,
                             0x1234U, expected, sizeof(expected)) == VP_RESULT_OK);
    memset(actual, 0, sizeof(actual));
    assert(calibration.read(calibration.context,
                            VP_CALIBRATION_STORE_ACCELEROMETER,
                            0x1234U, actual, sizeof(actual), &length)
           == VP_RESULT_OK);
    assert(length == sizeof(expected));
    assert(memcmp(actual, expected, sizeof(expected)) == 0);
    assert(calibration.read(calibration.context,
                            VP_CALIBRATION_STORE_GYROSCOPE,
                            0x1234U, actual, sizeof(actual), &length)
           == VP_RESULT_NOT_READY);
    assert(calibration.read(calibration.context,
                            (vp_calibration_store_kind_t)99,
                            0U, actual, sizeof(actual), &length)
           == VP_RESULT_INVALID_ARGUMENT);
    vp_esp32_nvs_store_close(&store);
}

static void test_failures_do_not_claim_commit(void)
{
    vp_esp32_nvs_store_t store;
    vp_parameter_storage_t parameters;
    const uint8_t original[] = {7U, 8U};
    const uint8_t replacement[] = {9U, 10U};
    uint8_t actual[4];
    uint16_t length = 0U;

    memset(durable, 0, sizeof(durable));
    pending_valid = false;
    fail_init = true;
    vp_esp32_nvs_store_init(&store);
    assert(vp_esp32_nvs_store_open(&store) == VP_RESULT_IO_ERROR);
    assert(!store.opened);
    fail_init = false;
    assert(vp_esp32_nvs_store_open(&store) == VP_RESULT_OK);
    parameters = vp_esp32_nvs_parameter_storage(&store);
    assert(parameters.write(parameters.context, original, sizeof(original))
           == VP_RESULT_OK);
    fail_commit = true;
    assert(parameters.write(parameters.context, replacement,
                            sizeof(replacement)) == VP_RESULT_IO_ERROR);
    fail_commit = false;
    assert(parameters.read(parameters.context, actual, sizeof(actual), &length)
           == VP_RESULT_OK);
    assert(length == sizeof(original));
    assert(memcmp(actual, original, sizeof(original)) == 0);
    vp_esp32_nvs_store_close(&store);
}

int main(void)
{
    test_open_and_storage_roundtrips();
    test_failures_do_not_claim_commit();
    return 0;
}
