#ifndef VEGAPILOT_ESP32_NVS_STORE_H
#define VEGAPILOT_ESP32_NVS_STORE_H

#include "../../calibration/calibration_store.h"
#include "../../mission/mission_store.h"
#include "../../parameters/parameters.h"

#include "nvs.h"

typedef struct {
    nvs_handle_t handle;
    bool opened;
} vp_esp32_nvs_store_t;

void vp_esp32_nvs_store_init(vp_esp32_nvs_store_t *store);
/* Initializes the default NVS partition and opens the VEGAPilot namespace.
 * This adapter does not explicitly erase/reformat storage; ESP-IDF NVS may
 * perform its documented internal recovery during initialization. Call
 * outside control loops and serialize accesses to one store instance.
 * Initialize with vp_esp32_nvs_store_init() and open once before close. */
vp_result_t vp_esp32_nvs_store_open(vp_esp32_nvs_store_t *store);
void vp_esp32_nvs_store_close(vp_esp32_nvs_store_t *store);

vp_parameter_storage_t vp_esp32_nvs_parameter_storage(
    vp_esp32_nvs_store_t *store);
vp_mission_storage_t vp_esp32_nvs_mission_storage(
    vp_esp32_nvs_store_t *store);
vp_calibration_storage_t vp_esp32_nvs_calibration_storage(
    vp_esp32_nvs_store_t *store);

#endif
