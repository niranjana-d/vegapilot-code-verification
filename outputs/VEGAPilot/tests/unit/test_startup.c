#include <assert.h>

#include "startup.h"

typedef struct {
    unsigned int next_step;
    unsigned int fail_step;
    unsigned int safe_calls;
    bool healthy;
    bool safe_fails;
} fake_startup_t;

static vp_result_t step(fake_startup_t *fake, unsigned int id)
{
    assert(id == fake->next_step);
    fake->next_step++;
    return id == fake->fail_step ? VP_RESULT_IO_ERROR : VP_RESULT_OK;
}

#define STEP_CALLBACK(name, id) \
    static vp_result_t name(void *context) \
    { return step((fake_startup_t *)context, id); }

STEP_CALLBACK(platform_init, 1U)
STEP_CALLBACK(configuration_init, 2U)
STEP_CALLBACK(drivers_init, 3U)
STEP_CALLBACK(sensors_init, 4U)
STEP_CALLBACK(actuators_init, 5U)
STEP_CALLBACK(scheduler_init, 6U)
STEP_CALLBACK(estimator_init, 7U)
STEP_CALLBACK(scheduler_start, 9U)

static vp_result_t force_safe(void *context)
{
    fake_startup_t *fake = (fake_startup_t *)context;
    fake->safe_calls++;
    if (fake->safe_fails) return VP_RESULT_IO_ERROR;
    return VP_RESULT_OK;
}

static vp_result_t health_check(void *context,
                                bool *out_ready,
                                uint32_t *out_failure_reasons)
{
    fake_startup_t *fake = (fake_startup_t *)context;
    assert(fake->next_step == 8U);
    fake->next_step++;
    *out_ready = fake->healthy;
    *out_failure_reasons = fake->healthy ? 0U : 0x24U;
    return VP_RESULT_OK;
}

static vp_startup_ops_t make_ops(fake_startup_t *fake)
{
    vp_startup_ops_t ops = {0};
    ops.context = fake;
    ops.platform_initialize = platform_init;
    ops.configuration_initialize = configuration_init;
    ops.drivers_initialize = drivers_init;
    ops.sensors_initialize = sensors_init;
    ops.actuators_initialize = actuators_init;
    ops.force_actuators_safe = force_safe;
    ops.scheduler_initialize = scheduler_init;
    ops.estimator_initialize = estimator_init;
    ops.health_check = health_check;
    ops.scheduler_start = scheduler_start;
    return ops;
}

static void test_successful_ordered_startup(void)
{
    fake_startup_t fake = {0U, 0U, 0U, true, false};
    vp_startup_ops_t ops = make_ops(&fake);
    vp_startup_state_t state;
    vp_startup_state_reset(&state);
    assert(vp_startup_run(&ops, &state) == VP_RESULT_OK);
    assert(state.stage == VP_STARTUP_STAGE_READY_DISARMED);
    assert(state.ready_disarmed);
    assert(fake.next_step == 10U);
    assert(fake.safe_calls == 2U);
    assert(vp_startup_run(&ops, &state) == VP_RESULT_INVALID_ARGUMENT);
}

static void test_health_failure_blocks_scheduler_start(void)
{
    fake_startup_t fake = {0U, 0U, 0U, false, false};
    vp_startup_ops_t ops = make_ops(&fake);
    vp_startup_state_t state;
    vp_startup_state_reset(&state);
    assert(vp_startup_run(&ops, &state) == VP_RESULT_NOT_READY);
    assert(!state.ready_disarmed);
    assert(state.stage == VP_STARTUP_STAGE_FAILED);
    assert(state.failure_stage == VP_STARTUP_STAGE_HEALTH_CHECK);
    assert(state.health_failure_reasons == 0x24U);
    assert(fake.next_step == 9U);
    assert(fake.safe_calls == 2U); /* once on init and once on failure */
}

static void test_failure_reasserts_safe_output(void)
{
    fake_startup_t fake = {0U, 7U, 0U, true, false};
    vp_startup_ops_t ops = make_ops(&fake);
    vp_startup_state_t state;
    vp_startup_state_reset(&state);
    assert(vp_startup_run(&ops, &state) == VP_RESULT_IO_ERROR);
    assert(state.failure_stage == VP_STARTUP_STAGE_ESTIMATOR);
    assert(fake.safe_calls == 2U);
    assert(!state.ready_disarmed);
}

int main(void)
{
    test_successful_ordered_startup();
    test_health_failure_blocks_scheduler_start();
    test_failure_reasserts_safe_output();
    return 0;
}
