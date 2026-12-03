#ifndef VEGAPILOT_SYSTEM_SCHEDULER_DIAGNOSTICS_BINDING_H
#define VEGAPILOT_SYSTEM_SCHEDULER_DIAGNOSTICS_BINDING_H

#include "../failsafe/failsafe.h"
#include "../logging/logging.h"
#include "../scheduler/scheduler.h"

#define VP_SCHEDULER_TIMING_LOG_EVENT_ID 0x5101U

typedef struct {
    uint8_t clean_completions_to_recover;
} vp_scheduler_diagnostics_config_t;

typedef struct {
    vp_scheduler_diagnostics_config_t config;
    uint16_t task_ids[VP_SCHEDULER_MAX_TASKS];
    uint8_t clean_streaks[VP_SCHEDULER_MAX_TASKS];
    bool degraded[VP_SCHEDULER_MAX_TASKS];
    uint8_t task_count;
    bool critical_timing_latched;
} vp_scheduler_diagnostics_binding_t;

typedef struct {
    vp_scheduler_timing_report_t timing;
    vp_result_t logging_result;
    bool timing_healthy;
    bool critical_timing_latched;
} vp_scheduler_diagnostics_output_t;

vp_result_t vp_scheduler_diagnostics_binding_initialize(
    const vp_scheduler_t *scheduler,
    const vp_scheduler_diagnostics_config_t *config,
    vp_scheduler_diagnostics_binding_t *out_binding);

/* Record timing, update flight-critical degradation/latch state, and enqueue
 * an event record for overruns. Logging congestion never blocks control. */
vp_result_t vp_scheduler_diagnostics_binding_record_completion(
    vp_scheduler_diagnostics_binding_t *binding,
    vp_scheduler_t *scheduler,
    vp_logging_t *logging,
    uint16_t task_id,
    vp_time_us_t release_time_us,
    vp_time_us_t start_time_us,
    vp_time_us_t finish_time_us,
    vp_scheduler_diagnostics_output_t *out_output);

/* Apply timing state to the existing readiness/failsafe inputs. */
vp_result_t vp_scheduler_diagnostics_binding_apply(
    const vp_scheduler_diagnostics_binding_t *binding,
    vp_flight_readiness_t *readiness,
    vp_failsafe_input_t *failsafe_input);

/* A severe critical-task timing latch clears only while disarmed and after
 * all tracked critical tasks have met the configured clean recovery count. */
vp_result_t vp_scheduler_diagnostics_binding_clear_latch(
    vp_scheduler_diagnostics_binding_t *binding,
    bool disarmed);

#endif /* VEGAPILOT_SYSTEM_SCHEDULER_DIAGNOSTICS_BINDING_H */
