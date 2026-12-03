#include <assert.h>
#include <string.h>

#include "../../firmware/system/scheduler_diagnostics_binding.h"

static vp_log_record_t last_logged_record;
static uint32_t logged_records;

vp_result_t vp_logging_emit(vp_logging_t *logging,
                            const vp_log_record_t *record)
{
    assert(logging != NULL);
    assert(record != NULL);
    last_logged_record = *record;
    logged_records++;
    return VP_RESULT_OK;
}

static void setup(vp_scheduler_t *scheduler,
                 vp_scheduler_diagnostics_binding_t *binding)
{
    const vp_scheduler_task_config_t tasks[] = {
        {1U, 1000U, 1000U, 0U, VP_SCHEDULER_TASK_FLIGHT_CRITICAL},
        {2U, 2000U, 1500U, 1U, VP_SCHEDULER_TASK_NONCRITICAL},
    };
    const vp_scheduler_policy_t policy = {10000U, 2U, 3U};
    const vp_scheduler_diagnostics_config_t config = {2U};
    assert(vp_scheduler_init(scheduler, tasks, 2U, &policy) == VP_RESULT_OK);
    assert(vp_scheduler_diagnostics_binding_initialize(
               scheduler, &config, binding) == VP_RESULT_OK);
}

static vp_scheduler_diagnostics_output_t record(
    vp_scheduler_diagnostics_binding_t *binding,
    vp_scheduler_t *scheduler,
    vp_logging_t *logging,
    uint16_t task_id,
    uint64_t release,
    uint64_t start,
    uint64_t finish)
{
    vp_scheduler_diagnostics_output_t output;
    memset(&output, 0, sizeof(output));
    assert(vp_scheduler_diagnostics_binding_record_completion(
               binding, scheduler, logging, task_id, release, start, finish,
               &output) == VP_RESULT_OK);
    return output;
}

static void test_repeated_critical_overruns_degrade_then_recover(void)
{
    vp_scheduler_t scheduler;
    vp_scheduler_diagnostics_binding_t binding;
    vp_scheduler_diagnostics_output_t output;
    vp_logging_t logging = {0};
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};
    setup(&scheduler, &binding);
    readiness.timing_healthy = true;
    failsafe_input.flight.timing_healthy = true;

    output = record(&binding, &scheduler, &logging, 1U, 0U, 0U, 1001U);
    assert(output.timing.overrun_level == VP_SCHEDULER_OVERRUN_ISOLATED);
    assert(output.timing_healthy);
    assert(last_logged_record.type == VP_LOG_RECORD_TIMING_DIAGNOSTIC);
    assert(last_logged_record.priority == VP_LOG_PRIORITY_WARNING);

    output = record(&binding, &scheduler, &logging, 1U, 1000U, 1000U, 2001U);
    assert(output.timing.overrun_level == VP_SCHEDULER_OVERRUN_REPEATED);
    assert(!output.timing_healthy);
    assert(vp_scheduler_diagnostics_binding_apply(
               &binding, &readiness, &failsafe_input) == VP_RESULT_OK);
    assert(!readiness.timing_healthy);
    assert(!failsafe_input.critical_control_failure);

    output = record(&binding, &scheduler, &logging, 1U, 2000U, 2000U, 3001U);
    assert(output.timing.overrun_level == VP_SCHEDULER_OVERRUN_SEVERE);
    assert(output.critical_timing_latched);
    assert(last_logged_record.priority == VP_LOG_PRIORITY_SAFETY);
    assert(vp_scheduler_diagnostics_binding_apply(
               &binding, &readiness, &failsafe_input) == VP_RESULT_OK);
    assert(failsafe_input.critical_control_failure);

    output = record(&binding, &scheduler, &logging, 1U, 3001U, 3001U, 4001U);
    assert(!output.timing.overrun);
    output = record(&binding, &scheduler, &logging, 1U, 4001U, 4001U, 5001U);
    assert(output.critical_timing_latched);
    assert(vp_scheduler_diagnostics_binding_clear_latch(&binding, false) ==
           VP_RESULT_NOT_READY);
    assert(vp_scheduler_diagnostics_binding_clear_latch(&binding, true) ==
           VP_RESULT_OK);

    readiness.timing_healthy = true;
    failsafe_input.flight.timing_healthy = true;
    failsafe_input.critical_control_failure = false;
    assert(vp_scheduler_diagnostics_binding_apply(
               &binding, &readiness, &failsafe_input) == VP_RESULT_OK);
    assert(readiness.timing_healthy);
    assert(!failsafe_input.critical_control_failure);
}

static void test_noncritical_overruns_do_not_inhibit_flight_readiness(void)
{
    vp_scheduler_t scheduler;
    vp_scheduler_diagnostics_binding_t binding;
    vp_scheduler_diagnostics_output_t output;
    vp_logging_t logging = {0};
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};
    setup(&scheduler, &binding);
    readiness.timing_healthy = true;
    failsafe_input.flight.timing_healthy = true;
    output = record(&binding, &scheduler, &logging, 2U, 0U, 0U, 2000U);
    assert(output.timing.overrun);
    output = record(&binding, &scheduler, &logging, 2U, 2000U, 2000U, 4000U);
    assert(output.timing.overrun_level == VP_SCHEDULER_OVERRUN_REPEATED);
    assert(output.timing_healthy);
    assert(vp_scheduler_diagnostics_binding_apply(
               &binding, &readiness, &failsafe_input) == VP_RESULT_OK);
    assert(readiness.timing_healthy);
    assert(!failsafe_input.critical_control_failure);
}

int main(void)
{
    test_repeated_critical_overruns_degrade_then_recover();
    test_noncritical_overruns_do_not_inhibit_flight_readiness();
    return 0;
}
