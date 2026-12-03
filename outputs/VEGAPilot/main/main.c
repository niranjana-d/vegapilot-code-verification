#include "esp_log.h"
#include "vp_time_esp32.h"

static const char *TAG = "vegapilot";

void app_main(void)
{
    /* Platform-boundary milestone only; no flight or actuator path exists. */
    const vp_time_source_t time_source = vp_esp32_time_source();
    const vp_time_us_t boot_time_us = time_source.now_us(time_source.context);

    ESP_LOGI(TAG,
             "VEGAPilot scaffold started at %llu us; flight functions are unavailable",
             (unsigned long long)boot_time_us);
}
