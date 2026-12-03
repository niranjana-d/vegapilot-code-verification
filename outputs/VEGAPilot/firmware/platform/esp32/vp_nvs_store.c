#include "vp_nvs_store.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "nvs_flash.h"

#define VP_NVS_NAMESPACE "vegapilot"
#define VP_NVS_PARAMETER_KEY "parameters"
#define VP_NVS_MISSION_KEY "mission"

static vp_result_t map_nvs_result(esp_err_t result)
{
    if (result == ESP_OK) return VP_RESULT_OK;
    if (result == ESP_ERR_NVS_NOT_FOUND) return VP_RESULT_NOT_READY;
    if (result == ESP_ERR_NVS_INVALID_LENGTH) return VP_RESULT_DATA_INVALID;
    return VP_RESULT_IO_ERROR;
}

static vp_result_t nvs_read_blob(vp_esp32_nvs_store_t *store,
                                 const char *key,
                                 uint8_t *buffer,
                                 uint16_t capacity,
                                 uint16_t *out_length)
{
    size_t required = 0U;
    esp_err_t result;

    if (store == NULL || !store->opened || key == NULL || buffer == NULL ||
        out_length == NULL || capacity == 0U) return VP_RESULT_INVALID_ARGUMENT;
    result = nvs_get_blob(store->handle, key, NULL, &required);
    if (result != ESP_OK) return map_nvs_result(result);
    if (required > capacity || required > UINT16_MAX)
        return VP_RESULT_INVALID_ARGUMENT;
    result = nvs_get_blob(store->handle, key, buffer, &required);
    if (result != ESP_OK) return map_nvs_result(result);
    *out_length = (uint16_t)required;
    return VP_RESULT_OK;
}

static vp_result_t nvs_write_blob(vp_esp32_nvs_store_t *store,
                                  const char *key,
                                  const uint8_t *data,
                                  uint16_t length)
{
    esp_err_t result;

    if (store == NULL || !store->opened || key == NULL || data == NULL ||
        length == 0U) return VP_RESULT_INVALID_ARGUMENT;
    result = nvs_set_blob(store->handle, key, data, length);
    if (result != ESP_OK) return map_nvs_result(result);
    return map_nvs_result(nvs_commit(store->handle));
}

static vp_result_t parameter_read(void *context, uint8_t *buffer,
                                  uint16_t capacity, uint16_t *out_length)
{
    return nvs_read_blob((vp_esp32_nvs_store_t *)context,
                         VP_NVS_PARAMETER_KEY, buffer, capacity, out_length);
}

static vp_result_t parameter_write(void *context, const uint8_t *data,
                                   uint16_t length)
{
    return nvs_write_blob((vp_esp32_nvs_store_t *)context,
                          VP_NVS_PARAMETER_KEY, data, length);
}

static vp_result_t mission_read(void *context, uint8_t *record,
                                uint16_t capacity, uint16_t *out_length)
{
    return nvs_read_blob((vp_esp32_nvs_store_t *)context,
                         VP_NVS_MISSION_KEY, record, capacity, out_length);
}

static vp_result_t mission_write(void *context, const uint8_t *record,
                                 uint16_t length)
{
    return nvs_write_blob((vp_esp32_nvs_store_t *)context,
                          VP_NVS_MISSION_KEY, record, length);
}

static vp_result_t calibration_key(vp_calibration_store_kind_t kind,
                                   uint32_t instance_id,
                                   char key[12])
{
    if (kind < VP_CALIBRATION_STORE_ACCELEROMETER ||
        kind > VP_CALIBRATION_STORE_RECEIVER || key == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    /* c + one hex kind digit + eight hex instance digits: 10 chars. */
    if (snprintf(key, 12U, "c%x%08" PRIx32, (unsigned)kind, instance_id) != 10)
        return VP_RESULT_IO_ERROR;
    return VP_RESULT_OK;
}

static vp_result_t calibration_read(void *context,
                                    vp_calibration_store_kind_t kind,
                                    uint32_t instance_id, uint8_t *record,
                                    uint16_t capacity, uint16_t *out_length)
{
    char key[12];
    vp_result_t result = calibration_key(kind, instance_id, key);
    if (result != VP_RESULT_OK) return result;
    return nvs_read_blob((vp_esp32_nvs_store_t *)context, key, record,
                         capacity, out_length);
}

static vp_result_t calibration_write(void *context,
                                     vp_calibration_store_kind_t kind,
                                     uint32_t instance_id,
                                     const uint8_t *record, uint16_t length)
{
    char key[12];
    vp_result_t result = calibration_key(kind, instance_id, key);
    if (result != VP_RESULT_OK) return result;
    return nvs_write_blob((vp_esp32_nvs_store_t *)context, key, record, length);
}

void vp_esp32_nvs_store_init(vp_esp32_nvs_store_t *store)
{
    if (store != NULL) memset(store, 0, sizeof(*store));
}

vp_result_t vp_esp32_nvs_store_open(vp_esp32_nvs_store_t *store)
{
    esp_err_t result;

    if (store == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (store->opened) return VP_RESULT_INVALID_ARGUMENT;
    result = nvs_flash_init();
    if (result != ESP_OK) return map_nvs_result(result);
    result = nvs_open(VP_NVS_NAMESPACE, NVS_READWRITE, &store->handle);
    if (result != ESP_OK) return map_nvs_result(result);
    store->opened = true;
    return VP_RESULT_OK;
}

void vp_esp32_nvs_store_close(vp_esp32_nvs_store_t *store)
{
    if (store != NULL && store->opened) {
        nvs_close(store->handle);
        memset(store, 0, sizeof(*store));
    }
}

vp_parameter_storage_t vp_esp32_nvs_parameter_storage(
    vp_esp32_nvs_store_t *store)
{
    const vp_parameter_storage_t storage = {store, parameter_read, parameter_write};
    return storage;
}

vp_mission_storage_t vp_esp32_nvs_mission_storage(
    vp_esp32_nvs_store_t *store)
{
    const vp_mission_storage_t storage = {store, mission_read, mission_write};
    return storage;
}

vp_calibration_storage_t vp_esp32_nvs_calibration_storage(
    vp_esp32_nvs_store_t *store)
{
    const vp_calibration_storage_t storage = {
        store, calibration_read, calibration_write
    };
    return storage;
}
