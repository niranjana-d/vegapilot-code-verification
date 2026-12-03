#include "scheduler.h"

#include <stddef.h>
#include <string.h>

static vp_scheduler_task_state_t *find_task(vp_scheduler_t *scheduler,
                                             uint16_t task_id)
{
    uint8_t i;

    for (i = 0U; i < scheduler->task_count; ++i) {
        if (scheduler->tasks[i].config.id == task_id) {
            return &scheduler->tasks[i];
        }
    }
    return NULL;
}

vp_result_t vp_scheduler_init(vp_scheduler_t *scheduler,
                             const vp_scheduler_task_config_t *tasks,
                             uint8_t task_count,
                             const vp_scheduler_policy_t *policy)
{
    uint8_t i;
    uint8_t j;

    if (scheduler == NULL || tasks == NULL || policy == NULL ||
        task_count == 0U || task_count > VP_SCHEDULER_MAX_TASKS ||
        policy->observation_window_us == 0U ||
        policy->repeated_overruns < 2U ||
        policy->severe_overruns <= policy->repeated_overruns ||
        policy->severe_overruns > VP_SCHEDULER_OVERRUN_HISTORY) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    for (i = 0U; i < task_count; ++i) {
        if (tasks[i].period_us == 0U || tasks[i].relative_deadline_us == 0U ||
            (tasks[i].criticality != VP_SCHEDULER_TASK_NONCRITICAL &&
             tasks[i].criticality != VP_SCHEDULER_TASK_FLIGHT_CRITICAL)) {
            return VP_RESULT_INVALID_ARGUMENT;
        }
        for (j = 0U; j < i; ++j) {
            if (tasks[j].id == tasks[i].id) {
                return VP_RESULT_INVALID_ARGUMENT;
            }
        }
    }

    memset(scheduler, 0, sizeof(*scheduler));
    scheduler->policy = *policy;
    scheduler->task_count = task_count;
    for (i = 0U; i < task_count; ++i) {
        scheduler->tasks[i].config = tasks[i];
    }
    scheduler->initialized = true;
    return VP_RESULT_OK;
}

vp_result_t vp_scheduler_record_completion(vp_scheduler_t *scheduler,
                                           uint16_t task_id,
                                           vp_time_us_t release_time_us,
                                           vp_time_us_t start_time_us,
                                           vp_time_us_t finish_time_us,
                                           vp_scheduler_timing_report_t *report)
{
    vp_scheduler_task_state_t *task;
    uint64_t response_time;
    uint64_t execution_time;
    if (scheduler == NULL || report == NULL || !scheduler->initialized ||
        start_time_us < release_time_us || finish_time_us < start_time_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    task = find_task(scheduler, task_id);
    if (task == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (task->has_completion && finish_time_us < task->last_completion_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    response_time = finish_time_us - release_time_us;
    execution_time = finish_time_us - start_time_us;
    while (task->overrun_count > 0U) {
        vp_time_us_t oldest = task->overrun_times[task->overrun_head];
        if (finish_time_us < oldest ||
            finish_time_us - oldest <= scheduler->policy.observation_window_us) {
            break;
        }
        task->overrun_head = (uint8_t)((task->overrun_head + 1U) %
                                       VP_SCHEDULER_OVERRUN_HISTORY);
        --task->overrun_count;
    }

    memset(report, 0, sizeof(*report));
    report->task_id = task_id;
    report->execution_time_us = execution_time > UINT32_MAX ? UINT32_MAX :
                                (uint32_t)execution_time;
    report->response_time_us = response_time > UINT32_MAX ? UINT32_MAX :
                               (uint32_t)response_time;
    if (task->total_completions < UINT32_MAX) {
        ++task->total_completions;
    }
    task->last_completion_us = finish_time_us;
    task->has_completion = true;
    report->total_completions = task->total_completions;
    report->overrun = response_time > task->config.relative_deadline_us;
    if (report->overrun) {
        task->overrun_times[(task->overrun_head + task->overrun_count) %
                            VP_SCHEDULER_OVERRUN_HISTORY] = finish_time_us;
        if (task->overrun_count < VP_SCHEDULER_OVERRUN_HISTORY) {
            ++task->overrun_count;
        } else {
            task->overrun_head = (uint8_t)((task->overrun_head + 1U) %
                                           VP_SCHEDULER_OVERRUN_HISTORY);
        }
        if (task->total_overruns < UINT32_MAX) {
            ++task->total_overruns;
        }
        if (task->consecutive_overruns < UINT32_MAX) {
            ++task->consecutive_overruns;
        }
    } else {
        task->consecutive_overruns = 0U;
    }

    report->overruns_in_window = task->overrun_count;
    report->total_overruns = task->total_overruns;
    report->consecutive_overruns = task->consecutive_overruns;
    if (!report->overrun) {
        report->overrun_level = VP_SCHEDULER_OVERRUN_NONE;
    } else if (task->overrun_count >= scheduler->policy.severe_overruns) {
        report->overrun_level = VP_SCHEDULER_OVERRUN_SEVERE;
    } else if (task->overrun_count >= scheduler->policy.repeated_overruns) {
        report->overrun_level = VP_SCHEDULER_OVERRUN_REPEATED;
    } else {
        report->overrun_level = VP_SCHEDULER_OVERRUN_ISOLATED;
    }
    report->recommend_health_degradation =
        report->overrun_level == VP_SCHEDULER_OVERRUN_REPEATED ||
        report->overrun_level == VP_SCHEDULER_OVERRUN_SEVERE;
    report->recommend_failsafe_review =
        report->overrun_level == VP_SCHEDULER_OVERRUN_SEVERE;

    return VP_RESULT_OK;
}

vp_result_t vp_scheduler_advance_release(vp_time_us_t previous_release_us,
                                         vp_time_us_t now_us,
                                         uint32_t period_us,
                                         vp_time_us_t *next_release_us,
                                         uint32_t *skipped_releases)
{
    uint64_t elapsed;
    uint64_t skipped;
    uint64_t increment;

    if (period_us == 0U || next_release_us == NULL || skipped_releases == NULL ||
        now_us < previous_release_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    elapsed = now_us - previous_release_us;
    skipped = elapsed / period_us;
    if (skipped > UINT32_MAX) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    increment = period_us - (elapsed % period_us);
    if (increment > UINT64_MAX - now_us) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *next_release_us = now_us + increment;
    *skipped_releases = (uint32_t)skipped;
    return VP_RESULT_OK;
}
