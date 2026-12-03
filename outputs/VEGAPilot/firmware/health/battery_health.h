#ifndef VEGAPILOT_HEALTH_BATTERY_HEALTH_H
#define VEGAPILOT_HEALTH_BATTERY_HEALTH_H

#include "../interfaces/battery.h"

typedef enum {
    VP_BATTERY_HEALTH_UNKNOWN = 0,
    VP_BATTERY_HEALTH_HEALTHY,
    VP_BATTERY_HEALTH_DEGRADED,
    VP_BATTERY_HEALTH_STALE,
    VP_BATTERY_HEALTH_FAULT
} vp_battery_health_status_t;

typedef struct {
    uint32_t required_fields;
    vp_time_us_t maximum_age_us;
    uint32_t failures_before_fault;
    float minimum_voltage_v;
    float maximum_voltage_v;
    float critical_voltage_v;
    float critical_recovery_voltage_v;
    float warning_voltage_v;
    float warning_recovery_voltage_v;
} vp_battery_health_config_t;

typedef struct {
    vp_battery_health_config_t config;
    vp_battery_health_status_t status;
    vp_battery_state_t battery_state;
    vp_result_t last_result;
    uint32_t failure_reasons;
    uint32_t consecutive_failures;
    bool has_sample;
    vp_time_us_t last_sample_time_us;
    uint32_t last_valid_fields;
    vp_battery_sample_t last_sample;
} vp_battery_health_t;

typedef struct {
    vp_battery_health_status_t status;
    vp_battery_state_t battery_state;
    vp_result_t last_result;
    uint32_t failure_reasons;
    uint32_t consecutive_failures;
    bool has_sample;
    bool battery_valid;
    bool battery_fresh;
    vp_time_us_t sample_age_us;
    uint32_t valid_fields;
    vp_battery_sample_t sample;
} vp_battery_health_snapshot_t;

enum {
    VP_BATTERY_FAIL_READ = 1U << 0,
    VP_BATTERY_FAIL_TIMESTAMP = 1U << 1,
    VP_BATTERY_FAIL_FIELDS = 1U << 2,
    VP_BATTERY_FAIL_VALUE = 1U << 3,
    VP_BATTERY_FAIL_STATE = 1U << 4
};

vp_result_t vp_battery_health_initialize(
    const vp_battery_health_config_t *config,
    vp_battery_health_t *out_health);

/* Record one driver result; NOT_READY is not counted as a failure. */
vp_result_t vp_battery_health_observe(
    vp_battery_health_t *health,
    vp_result_t read_result,
    const vp_battery_sample_t *sample,
    vp_time_us_t now_us);

/* Freshness is recomputed against the caller's monotonic clock. */
vp_result_t vp_battery_health_get_snapshot(
    const vp_battery_health_t *health,
    vp_time_us_t now_us,
    vp_battery_health_snapshot_t *out_snapshot);

#endif /* VEGAPILOT_HEALTH_BATTERY_HEALTH_H */
