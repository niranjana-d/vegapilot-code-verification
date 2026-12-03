#ifndef VEGAPILOT_SCHEDULER_H
#define VEGAPILOT_SCHEDULER_H

#include "types.h"

#define VP_SCHEDULER_MAX_TASKS 16U
#define VP_SCHEDULER_OVERRUN_HISTORY 8U

typedef enum {
    VP_SCHEDULER_TASK_NONCRITICAL = 0,
    VP_SCHEDULER_TASK_FLIGHT_CRITICAL = 1
} vp_scheduler_criticality_t;

/* Values are supplied by the platform/integration layer; no rates are assumed. */
typedef struct {
    uint16_t id;
    uint32_t period_us;
    uint32_t relative_deadline_us;
    uint8_t priority_rank;
    vp_scheduler_criticality_t criticality;
} vp_scheduler_task_config_t;

typedef struct {
    uint32_t observation_window_us;
    uint8_t repeated_overruns;
    uint8_t severe_overruns;
} vp_scheduler_policy_t;

typedef enum {
    VP_SCHEDULER_OVERRUN_NONE = 0,
    VP_SCHEDULER_OVERRUN_ISOLATED,
    VP_SCHEDULER_OVERRUN_REPEATED,
    VP_SCHEDULER_OVERRUN_SEVERE
} vp_scheduler_overrun_level_t;

typedef struct {
    uint16_t task_id;
    vp_scheduler_overrun_level_t overrun_level;
    uint32_t execution_time_us;
    uint32_t response_time_us;
    uint32_t overruns_in_window;
    uint32_t total_completions;
    uint32_t total_overruns;
    uint32_t consecutive_overruns;
    bool overrun;
    bool recommend_health_degradation;
    bool recommend_failsafe_review;
    /* Timing observations never issue an arm/disarm command. */
} vp_scheduler_timing_report_t;

typedef struct {
    vp_scheduler_task_config_t config;
    vp_time_us_t overrun_times[VP_SCHEDULER_OVERRUN_HISTORY];
    uint8_t overrun_head;
    uint8_t overrun_count;
    uint32_t total_completions;
    uint32_t total_overruns;
    uint32_t consecutive_overruns;
    vp_time_us_t last_completion_us;
    bool has_completion;
} vp_scheduler_task_state_t;

typedef struct {
    vp_scheduler_policy_t policy;
    vp_scheduler_task_state_t tasks[VP_SCHEDULER_MAX_TASKS];
    uint8_t task_count;
    bool initialized;
} vp_scheduler_t;

/* Initialize with explicit task timing, priority, criticality and overrun policy. */
vp_result_t vp_scheduler_init(vp_scheduler_t *scheduler,
                             const vp_scheduler_task_config_t *tasks,
                             uint8_t task_count,
                             const vp_scheduler_policy_t *policy);

/* Record one task completion using the platform's monotonic microsecond clock. */
vp_result_t vp_scheduler_record_completion(vp_scheduler_t *scheduler,
                                           uint16_t task_id,
                                           vp_time_us_t release_time_us,
                                           vp_time_us_t start_time_us,
                                           vp_time_us_t finish_time_us,
                                           vp_scheduler_timing_report_t *report);

/* Advance an absolute periodic release without accumulating execution drift. */
vp_result_t vp_scheduler_advance_release(vp_time_us_t previous_release_us,
                                         vp_time_us_t now_us,
                                         uint32_t period_us,
                                         vp_time_us_t *next_release_us,
                                         uint32_t *skipped_releases);

#endif /* VEGAPILOT_SCHEDULER_H */
