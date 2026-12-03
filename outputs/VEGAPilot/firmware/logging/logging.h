#ifndef VEGAPILOT_LOGGING_H
#define VEGAPILOT_LOGGING_H

#include "../common/types.h"

#define VP_LOGGING_MAX_RECORDS 64U
#define VP_LOGGING_MAX_PAYLOAD 64U

typedef enum {
    VP_LOG_PRIORITY_DEBUG = 0,
    VP_LOG_PRIORITY_INFO,
    VP_LOG_PRIORITY_WARNING,
    VP_LOG_PRIORITY_SAFETY,
    VP_LOG_PRIORITY_COUNT
} vp_log_priority_t;

typedef enum {
    VP_LOG_RECORD_EVENT = 1,
    VP_LOG_RECORD_VEHICLE_STATE,
    VP_LOG_RECORD_HEALTH,
    VP_LOG_RECORD_CONTROL_DIAGNOSTIC,
    VP_LOG_RECORD_TIMING_DIAGNOSTIC
} vp_log_record_type_t;

/* Payload schema is defined by the producer's event/type ID. No strings or
 * dynamic storage are used in the record envelope.
 */
typedef struct {
    uint64_t timestamp_us;
    uint16_t event_id;
    uint8_t type;
    uint8_t priority;
    uint8_t payload_length;
    uint8_t payload[VP_LOGGING_MAX_PAYLOAD];
} vp_log_record_t;

/* Called only by the logger/drain task. Must be bounded and nonblocking;
 * NOT_READY means storage is full. It runs while the logging try-lock is held.
 */
typedef vp_result_t (*vp_logging_write_fn)(void *context,
                                           const vp_log_record_t *record);

typedef struct {
    void *context;
    vp_logging_write_fn write_record;
} vp_logging_sink_t;

typedef struct {
    uint8_t capacity; /* 1..VP_LOGGING_MAX_RECORDS */
    void *lock_context;
    /* Must be a non-waiting try-lock suitable for flight-critical callers. */
    bool (*try_lock)(void *context);
    void (*unlock)(void *context);
} vp_logging_config_t;

typedef struct {
    uint32_t dropped_by_priority[VP_LOG_PRIORITY_COUNT];
    uint32_t records_written;
    uint32_t storage_errors;
    uint8_t queued_records;
    uint8_t queue_high_watermark;
    bool storage_full;
} vp_logging_stats_t;

typedef struct {
    vp_logging_config_t config;
    vp_logging_sink_t sink;
    vp_log_record_t queue[VP_LOGGING_MAX_RECORDS];
    uint8_t count;
    bool initialized;
    bool storage_full;
    uint32_t dropped_by_priority[VP_LOG_PRIORITY_COUNT];
    uint32_t records_written;
    uint32_t storage_errors;
    uint8_t queue_high_watermark;
} vp_logging_t;

vp_result_t vp_logging_initialize(vp_logging_t *logging,
                                  const vp_logging_config_t *config,
                                  const vp_logging_sink_t *sink);

/* Bounded RAM-only operation: no storage callback, waiting, or allocation. */
vp_result_t vp_logging_emit(vp_logging_t *logging,
                            const vp_log_record_t *record);

/* Call from a lower-priority logger task. Writes the highest-priority item. */
vp_result_t vp_logging_drain_one(vp_logging_t *logging);
vp_result_t vp_logging_storage_recovered(vp_logging_t *logging);
vp_result_t vp_logging_get_stats(const vp_logging_t *logging,
                                 vp_logging_stats_t *out_stats);

#endif /* VEGAPILOT_LOGGING_H */
