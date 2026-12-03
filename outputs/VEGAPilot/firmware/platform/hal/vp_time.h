#ifndef VEGAPILOT_HAL_VP_TIME_H
#define VEGAPILOT_HAL_VP_TIME_H

#include "../../common/types.h"

/* Boot-relative monotonic microseconds; not wall-clock or persistent time. */
typedef struct {
    void *context;
    vp_time_us_t (*now_us)(void *context);
} vp_time_source_t;

#endif /* VEGAPILOT_HAL_VP_TIME_H */
