#ifndef VEGAPILOT_INTERFACES_BATTERY_H
#define VEGAPILOT_INTERFACES_BATTERY_H

#include "../common/types.h"

typedef enum {
    VP_BATTERY_STATE_UNKNOWN = 0,
    VP_BATTERY_STATE_NORMAL,
    VP_BATTERY_STATE_LOW,
    VP_BATTERY_STATE_CRITICAL
} vp_battery_state_t;

enum {
    VP_BATTERY_HAS_VOLTAGE = 1U << 0,
    VP_BATTERY_HAS_CURRENT = 1U << 1,
    VP_BATTERY_HAS_CONSUMED_MAH = 1U << 2,
    VP_BATTERY_HAS_STATE = 1U << 3
};

typedef struct {
    vp_time_us_t sample_time_us;
    bool timestamp_valid;
    uint32_t valid_fields;
    float voltage_v;
    float current_a;
    float consumed_mah;
    vp_battery_state_t state;
} vp_battery_sample_t;

typedef struct {
    void *context;
    vp_result_t (*initialize)(void *context);
    vp_result_t (*read)(void *context, vp_battery_sample_t *out_sample);
} vp_battery_interface_t;

/*
 * Callbacks are bounded and must not allocate dynamically. Readers clear the
 * output sample before filling it. ADC scaling and battery-state thresholds
 * are platform/configuration inputs.
 */

#endif /* VEGAPILOT_INTERFACES_BATTERY_H */
