#ifndef VEGAPILOT_TEST_NVS_FLASH_H
#define VEGAPILOT_TEST_NVS_FLASH_H

#include "nvs.h"

#define ESP_ERR_NVS_NO_FREE_PAGES 0x110d

esp_err_t nvs_flash_init(void);

#endif
