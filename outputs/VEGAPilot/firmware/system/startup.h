#ifndef VEGAPILOT_SYSTEM_STARTUP_H
#define VEGAPILOT_SYSTEM_STARTUP_H

#include "../common/types.h"

typedef enum {
    VP_STARTUP_STAGE_IDLE = 0,
    VP_STARTUP_STAGE_PLATFORM,
    VP_STARTUP_STAGE_CONFIGURATION,
    VP_STARTUP_STAGE_DRIVERS,
    VP_STARTUP_STAGE_SENSORS,
    VP_STARTUP_STAGE_ACTUATORS,
    VP_STARTUP_STAGE_FORCE_SAFE,
    VP_STARTUP_STAGE_SCHEDULER,
    VP_STARTUP_STAGE_ESTIMATOR,
    VP_STARTUP_STAGE_HEALTH_CHECK,
    VP_STARTUP_STAGE_SCHEDULER_START,
    VP_STARTUP_STAGE_READY_DISARMED,
    VP_STARTUP_STAGE_FAILED
} vp_startup_stage_t;

typedef vp_result_t (*vp_startup_step_fn)(void *context);
typedef vp_result_t (*vp_startup_health_fn)(void *context,
                                            bool *out_ready,
                                            uint32_t *out_failure_reasons);

/* Callbacks are platform/application bindings; startup itself stays portable. */
typedef struct {
    void *context;
    vp_startup_step_fn platform_initialize;
    vp_startup_step_fn configuration_initialize;
    vp_startup_step_fn drivers_initialize;
    vp_startup_step_fn sensors_initialize;
    /* Must configure hardware to its verified safe output before returning. */
    vp_startup_step_fn actuators_initialize;
    vp_result_t (*force_actuators_safe)(void *context);
    /* Configure tasks, but do not release them until scheduler_start. */
    vp_startup_step_fn scheduler_initialize;
    vp_startup_step_fn estimator_initialize;
    vp_startup_health_fn health_check;
    vp_startup_step_fn scheduler_start;
} vp_startup_ops_t;

typedef struct {
    vp_startup_stage_t stage;
    vp_startup_stage_t failure_stage;
    vp_result_t failure_result;
    vp_result_t safe_output_result;
    uint32_t health_failure_reasons;
    bool started;
    bool actuator_init_attempted;
    bool actuators_initialized;
    bool ready_disarmed;
    bool safety_output_failed;
} vp_startup_state_t;

void vp_startup_state_reset(vp_startup_state_t *state);
/* Reset state before the first run; a startup state may only be run once. */
vp_result_t vp_startup_run(const vp_startup_ops_t *ops,
                           vp_startup_state_t *state);

#endif /* VEGAPILOT_SYSTEM_STARTUP_H */
