#include <assert.h>
#include <stdint.h>

#include "scheduler.h"

static void test_deadline_classification_and_window(void)
{
    const vp_scheduler_task_config_t tasks[] = {
        {1U, 1000U, 1000U, 4U, VP_SCHEDULER_TASK_FLIGHT_CRITICAL},
    };
    const vp_scheduler_policy_t policy = {2000U, 2U, 3U};
    vp_scheduler_t scheduler;
    vp_scheduler_timing_report_t report;

    assert(vp_scheduler_init(&scheduler, tasks, 1U, &policy) == VP_RESULT_OK);
    assert(vp_scheduler_record_completion(&scheduler, 1U, 100U, 150U, 1100U,
                                          &report) == VP_RESULT_OK);
    assert(!report.overrun); /* Equality with the deadline is on time. */
    assert(report.overrun_level == VP_SCHEDULER_OVERRUN_NONE);

    assert(vp_scheduler_record_completion(&scheduler, 1U, 1200U, 1210U, 2201U,
                                          &report) == VP_RESULT_OK);
    assert(report.overrun);
    assert(report.overrun_level == VP_SCHEDULER_OVERRUN_ISOLATED);
    assert(!report.recommend_health_degradation);
    assert(!report.recommend_failsafe_review);

    assert(vp_scheduler_record_completion(&scheduler, 1U, 2300U, 2310U, 3301U,
                                          &report) == VP_RESULT_OK);
    assert(report.overrun_level == VP_SCHEDULER_OVERRUN_REPEATED);
    assert(report.recommend_health_degradation);
    assert(!report.recommend_failsafe_review);

    assert(vp_scheduler_record_completion(&scheduler, 1U, 3400U, 3410U, 4401U,
                                          &report) == VP_RESULT_OK);
    assert(report.overrun_level == VP_SCHEDULER_OVERRUN_SEVERE);
    assert(report.recommend_failsafe_review);
    assert(report.total_overruns == 3U);

    assert(vp_scheduler_record_completion(&scheduler, 1U, 7000U, 7010U, 7011U,
                                          &report) == VP_RESULT_OK);
    assert(report.overruns_in_window == 0U);
    assert(report.consecutive_overruns == 0U);
}

static void test_configuration_and_timestamps(void)
{
    const vp_scheduler_task_config_t duplicate[] = {
        {7U, 1000U, 1000U, 1U, VP_SCHEDULER_TASK_NONCRITICAL},
        {7U, 2000U, 1000U, 2U, VP_SCHEDULER_TASK_NONCRITICAL},
    };
    const vp_scheduler_policy_t policy = {5000U, 2U, 4U};
    vp_scheduler_t scheduler;
    vp_scheduler_timing_report_t report;
    assert(vp_scheduler_init(&scheduler, duplicate, 2U, &policy) ==
           VP_RESULT_INVALID_ARGUMENT);

    {
        const vp_scheduler_task_config_t task =
            {9U, 1000U, 500U, 3U, VP_SCHEDULER_TASK_NONCRITICAL};
        assert(vp_scheduler_init(&scheduler, &task, 1U, &policy) == VP_RESULT_OK);
        assert(vp_scheduler_record_completion(&scheduler, 9U, 100U, 99U, 200U,
                                              &report) == VP_RESULT_INVALID_ARGUMENT);
        assert(vp_scheduler_record_completion(&scheduler, 9U, 100U, 101U, 200U,
                                              &report) == VP_RESULT_OK);
        assert(vp_scheduler_record_completion(&scheduler, 9U, 300U, 301U, 250U,
                                              &report) == VP_RESULT_INVALID_ARGUMENT);
        assert(vp_scheduler_record_completion(&scheduler, 10U, 300U, 301U, 350U,
                                              &report) == VP_RESULT_INVALID_ARGUMENT);
    }
}

static void test_absolute_release_arithmetic(void)
{
    vp_time_us_t next;
    uint32_t skipped;
    assert(vp_scheduler_advance_release(100U, 100U, 20U, &next, &skipped) ==
           VP_RESULT_OK);
    assert(next == 120U && skipped == 0U);
    assert(vp_scheduler_advance_release(100U, 165U, 20U, &next, &skipped) ==
           VP_RESULT_OK);
    assert(next == 180U && skipped == 3U);
    assert(vp_scheduler_advance_release(100U, 165U, 0U, &next, &skipped) ==
           VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_deadline_classification_and_window();
    test_configuration_and_timestamps();
    test_absolute_release_arithmetic();
    return 0;
}
