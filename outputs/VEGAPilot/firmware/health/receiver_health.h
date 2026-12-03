#ifndef VEGAPILOT_RECEIVER_HEALTH_H
#define VEGAPILOT_RECEIVER_HEALTH_H

#include "../interfaces/receiver.h"

typedef enum {
    VP_RECEIVER_HEALTH_UNKNOWN = 0,
    VP_RECEIVER_HEALTH_HEALTHY,
    VP_RECEIVER_HEALTH_DEGRADED,
    VP_RECEIVER_HEALTH_STALE,
    VP_RECEIVER_HEALTH_FAULT
} vp_receiver_health_status_t;

enum {
    VP_RECEIVER_FAIL_READ = 1U << 0,
    VP_RECEIVER_FAIL_SOURCE = 1U << 1,
    VP_RECEIVER_FAIL_TIMESTAMP = 1U << 2,
    VP_RECEIVER_FAIL_CHANNELS = 1U << 3,
    VP_RECEIVER_FAIL_RANGE = 1U << 4,
    VP_RECEIVER_FAIL_AUXILIARY = 1U << 5,
    VP_RECEIVER_FAIL_FAILSAFE_STATUS = 1U << 6,
    VP_RECEIVER_FAIL_FAILSAFE_ACTIVE = 1U << 7
};

typedef struct {
    uint32_t required_fields;
    uint8_t required_auxiliary_count;
    vp_time_us_t maximum_age_us;
    uint32_t failures_before_fault;
    uint32_t valid_frames_to_recover;
    bool require_failsafe_status;
} vp_receiver_health_config_t;

typedef struct {
    vp_receiver_health_config_t config;
    vp_receiver_health_status_t status;
    vp_result_t last_result;
    uint32_t failure_reasons;
    uint32_t consecutive_failures;
    uint32_t consecutive_valid_frames;
    bool has_sample;
    vp_time_us_t last_sample_time_us;
    uint32_t last_valid_fields;
    uint8_t last_auxiliary_count;
} vp_receiver_health_t;

typedef struct {
    vp_receiver_health_status_t status;
    vp_result_t last_result;
    uint32_t failure_reasons;
    uint32_t consecutive_failures;
    bool has_sample;
    bool receiver_valid;
    bool receiver_fresh;
    bool receiver_healthy;
    bool control_input_valid;
    vp_time_us_t sample_age_us;
    vp_time_us_t sample_time_us;
    uint32_t valid_fields;
    uint8_t auxiliary_count;
} vp_receiver_health_snapshot_t;

/* Timeout and timestamps use the same monotonic clock as the receiver driver. */
vp_result_t vp_receiver_health_initialize(
    const vp_receiver_health_config_t *config,
    vp_receiver_health_t *out_health);

/* Record one read; invalid frames update health state and return OK. */
vp_result_t vp_receiver_health_observe(
    vp_receiver_health_t *health,
    vp_result_t read_result,
    const vp_receiver_sample_t *sample,
    vp_time_us_t now_us);

/* Derive freshness and readiness without requiring a new receiver read. */
vp_result_t vp_receiver_health_get_snapshot(
    const vp_receiver_health_t *health,
    vp_time_us_t now_us,
    vp_receiver_health_snapshot_t *out_snapshot);

#endif /* VEGAPILOT_RECEIVER_HEALTH_H */
