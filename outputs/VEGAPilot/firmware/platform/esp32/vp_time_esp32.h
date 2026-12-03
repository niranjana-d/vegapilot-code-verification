#ifndef VEGAPILOT_ESP32_VP_TIME_H
#define VEGAPILOT_ESP32_VP_TIME_H

#include "vp_time.h"

/* Returns the ESP-IDF monotonic time provider; configures no peripherals. */
vp_time_source_t vp_esp32_time_source(void);

#endif /* VEGAPILOT_ESP32_VP_TIME_H */
