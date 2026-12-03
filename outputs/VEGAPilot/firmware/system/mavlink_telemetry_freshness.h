#ifndef VEGAPILOT_SYSTEM_MAVLINK_TELEMETRY_FRESHNESS_H
#define VEGAPILOT_SYSTEM_MAVLINK_TELEMETRY_FRESHNESS_H

#include "../communication/mavlink/mavlink_standard_telemetry.h"

typedef struct {
    bool timestamp_valid;
    vp_time_us_t sample_time_us;
    vp_time_us_t maximum_age_us;
} vp_telemetry_sample_age_t;

/* Acquisition times and maximum ages use the same monotonic clock as now_us. */
typedef struct {
    vp_telemetry_sample_age_t attitude;
    vp_telemetry_sample_age_t estimated_position;
    vp_telemetry_sample_age_t raw_gps;
    vp_telemetry_sample_age_t battery;
} vp_mavlink_telemetry_freshness_t;

/*
 * Clears validity for streams with absent, future, or expired timestamps.
 * It never sets a stream valid and does not alter payload values or heartbeat.
 */
vp_result_t vp_mavlink_telemetry_freshness_apply(
    vp_mavlink_telemetry_snapshot_t *snapshot,
    const vp_mavlink_telemetry_freshness_t *freshness,
    vp_time_us_t now_us);

#endif
