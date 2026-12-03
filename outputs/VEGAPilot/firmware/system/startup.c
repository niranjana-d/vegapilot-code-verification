#include "startup.h"

#include <stddef.h>
#include <string.h>

static vp_result_t record_failure(const vp_startup_ops_t *ops,
                                  vp_startup_state_t *state,
                                  vp_startup_stage_t stage,
                                  vp_result_t cause)
{
    state->stage = VP_STARTUP_STAGE_FAILED;
    state->failure_stage = stage;
    state->failure_result = cause;
    state->ready_disarmed = false;

    if (state->actuator_init_attempted) {
        state->safe_output_result =
            ops->force_actuators_safe(ops->context);
        if (state->safe_output_result != VP_RESULT_OK) {
            state->safety_output_failed = true;
            return state->safe_output_result;
        }
    }
    return cause;
}

static vp_result_t run_step(const vp_startup_ops_t *ops,
                            vp_startup_state_t *state,
                            vp_startup_stage_t stage,
                            vp_startup_step_fn step)
{
    vp_result_t result;

    state->stage = stage;
    result = step(ops->context);
    if (result != VP_RESULT_OK) {
        return record_failure(ops, state, stage, result);
    }
    return VP_RESULT_OK;
}

void vp_startup_state_reset(vp_startup_state_t *state)
{
    if (state != NULL) {
        memset(state, 0, sizeof(*state));
        state->stage = VP_STARTUP_STAGE_IDLE;
        state->failure_result = VP_RESULT_OK;
        state->safe_output_result = VP_RESULT_OK;
    }
}

vp_result_t vp_startup_run(const vp_startup_ops_t *ops,
                           vp_startup_state_t *state)
{
    vp_result_t result;
    bool ready = false;
    uint32_t health_failure_reasons = 0U;

    if (ops == NULL || state == NULL || state->started ||
        ops->platform_initialize == NULL ||
        ops->configuration_initialize == NULL ||
        ops->drivers_initialize == NULL || ops->sensors_initialize == NULL ||
        ops->actuators_initialize == NULL ||
        ops->force_actuators_safe == NULL ||
        ops->scheduler_initialize == NULL || ops->estimator_initialize == NULL ||
        ops->health_check == NULL || ops->scheduler_start == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    state->started = true;
    result = run_step(ops, state, VP_STARTUP_STAGE_PLATFORM,
                      ops->platform_initialize);
    if (result != VP_RESULT_OK) return result;
    result = run_step(ops, state, VP_STARTUP_STAGE_CONFIGURATION,
                      ops->configuration_initialize);
    if (result != VP_RESULT_OK) return result;
    result = run_step(ops, state, VP_STARTUP_STAGE_DRIVERS,
                      ops->drivers_initialize);
    if (result != VP_RESULT_OK) return result;
    result = run_step(ops, state, VP_STARTUP_STAGE_SENSORS,
                      ops->sensors_initialize);
    if (result != VP_RESULT_OK) return result;
    state->stage = VP_STARTUP_STAGE_ACTUATORS;
    state->actuator_init_attempted = true;
    result = ops->actuators_initialize(ops->context);
    if (result != VP_RESULT_OK) {
        /* Try to restore safe output even after a partial actuator init. */
        return record_failure(ops, state, VP_STARTUP_STAGE_ACTUATORS, result);
    }
    state->actuators_initialized = true;

    state->stage = VP_STARTUP_STAGE_FORCE_SAFE;
    result = ops->force_actuators_safe(ops->context);
    if (result != VP_RESULT_OK) {
        return record_failure(ops, state, VP_STARTUP_STAGE_FORCE_SAFE, result);
    }
    result = run_step(ops, state, VP_STARTUP_STAGE_SCHEDULER,
                      ops->scheduler_initialize);
    if (result != VP_RESULT_OK) return result;
    result = run_step(ops, state, VP_STARTUP_STAGE_ESTIMATOR,
                      ops->estimator_initialize);
    if (result != VP_RESULT_OK) return result;

    state->stage = VP_STARTUP_STAGE_HEALTH_CHECK;
    result = ops->health_check(ops->context, &ready,
                               &health_failure_reasons);
    state->health_failure_reasons = health_failure_reasons;
    if (result != VP_RESULT_OK) {
        return record_failure(ops, state, VP_STARTUP_STAGE_HEALTH_CHECK, result);
    }
    if (!ready) {
        return record_failure(ops, state, VP_STARTUP_STAGE_HEALTH_CHECK,
                              VP_RESULT_NOT_READY);
    }

    state->stage = VP_STARTUP_STAGE_FORCE_SAFE;
    result = ops->force_actuators_safe(ops->context);
    if (result != VP_RESULT_OK) {
        return record_failure(ops, state, VP_STARTUP_STAGE_FORCE_SAFE, result);
    }
    result = run_step(ops, state, VP_STARTUP_STAGE_SCHEDULER_START,
                      ops->scheduler_start);
    if (result != VP_RESULT_OK) return result;

    state->ready_disarmed = true;
    state->stage = VP_STARTUP_STAGE_READY_DISARMED;
    return VP_RESULT_OK;
}
