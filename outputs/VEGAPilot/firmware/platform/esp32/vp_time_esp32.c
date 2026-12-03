#include "vp_time_esp32.h"

#include "esp_timer.h"

static vp_time_us_t esp32_now_us(void *context)
{
    (void)context;
    /* ESP-IDF initializes ESP Timer before app_main is entered. */
    return (vp_time_us_t)esp_timer_get_time();
}

vp_time_source_t vp_esp32_time_source(void)
{
    const vp_time_source_t source = {
        .context = NULL,
        .now_us = esp32_now_us,
    };
    return source;
}
