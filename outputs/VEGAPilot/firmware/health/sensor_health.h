#ifndef VEGAPILOT_SENSOR_HEALTH_H
#define VEGAPILOT_SENSOR_HEALTH_H

#include "../interfaces/sensors.h"

typedef enum {
    VP_SENSOR_HEALTH_UNKNOWN = 0,
    VP_SENSOR_HEALTH_HEALTHY,
    VP_SENSOR_HEALTH_DEGRADED,
    VP_SENSOR_HEALTH_STALE,
    VP_SENSOR_HEALTH_FAULT
} vp_sensor_health_status_t;

typedef struct {
    uint32_t required_fields;
    vp_time_us_t maximum_age_us;
    uint32_t failures_before_fault;
} vp_sensor_health_config_t;

typedef struct {
    vp_sensor_health_config_t config;
    vp_sensor_health_status_t status;
    vp_result_t last_result;
    bool has_sample;
    vp_time_us_t last_sample_time_us;
    uint32_t last_valid_fields;
    uint32_t consecutive_failures;
} vp_sensor_health_t;

typedef struct {
    vp_sensor_health_status_t status;
    vp_result_t last_result;
    bool has_sample;
    vp_time_us_t sample_time_us;
    vp_time_us_t sample_age_us;
    uint32_t last_valid_fields;
    uint32_t consecutive_failures;
} vp_sensor_health_snapshot_t;

/* `maximum_age_us` and sample timestamps must use the same monotonic clock. */
vp_result_t vp_sensor_health_initialize(
    const vp_sensor_health_config_t *config,
    vp_sensor_health_t *out_health);

/* Observe one driver result. NOT_READY does not count as a failure. */
vp_result_t vp_sensor_health_observe(
    vp_sensor_health_t *health,
    vp_result_t read_result,
    const vp_sample_header_t *header,
    uint32_t valid_fields,
    vp_time_us_t now_us);

/* Freshness is derived at query time so callers can evaluate without a read. */
vp_result_t vp_sensor_health_get_snapshot(
    const vp_sensor_health_t *health,
    vp_time_us_t now_us,
    vp_sensor_health_snapshot_t *out_snapshot);

#endif /* VEGAPILOT_SENSOR_HEALTH_H */
