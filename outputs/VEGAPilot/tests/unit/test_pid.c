#include <assert.h>
#include <math.h>

#include "pid.h"

static vp_pid_config_t test_config(void)
{
    const vp_pid_config_t config = {
        2.0f, 1.0f, 0.5f, 0.02f, 2.0f, 0.001f, 0.1f,
        -1.0f, 1.0f, -0.5f, 0.5f,
    };
    return config;
}

static void test_disabled_enable_and_proportional_output(void)
{
    vp_pid_t pid;
    vp_pid_output_t output;
    const vp_pid_config_t config = test_config();
    assert(vp_pid_initialize(&config, &pid) == VP_RESULT_OK);
    assert(vp_pid_step(&pid, 0.5f, 0.0f, 0.01f, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.output == 0.0f && !output.enabled);
    assert(vp_pid_set_enabled(&pid, true) == VP_RESULT_OK);
    assert(vp_pid_step(&pid, 0.5f, 0.0f, 0.01f, &output) == VP_RESULT_OK);
    assert(fabsf(output.output - 1.0f) < 0.00001f);
}

static void test_output_limit_anti_windup_and_recovery(void)
{
    vp_pid_t pid;
    vp_pid_output_t output;
    const vp_pid_config_t config = test_config();
    uint32_t i;
    assert(vp_pid_initialize(&config, &pid) == VP_RESULT_OK);
    assert(vp_pid_set_enabled(&pid, true) == VP_RESULT_OK);
    for (i = 0U; i < 100U; i++) {
        assert(vp_pid_step(&pid, 10.0f, 0.0f, 0.01f, &output) ==
               VP_RESULT_OK);
        assert(output.output == 1.0f);
        assert(output.saturated);
    }
    assert(pid.integrator <= 0.5f);
    assert(vp_pid_step(&pid, 0.0f, 0.0f, 0.01f, &output) == VP_RESULT_OK);
    assert(output.output < 1.0f);
}

static void test_derivative_hold_tracking_and_reset(void)
{
    vp_pid_t pid;
    vp_pid_output_t output;
    const vp_pid_config_t config = test_config();
    assert(vp_pid_initialize(&config, &pid) == VP_RESULT_OK);
    assert(vp_pid_set_enabled(&pid, true) == VP_RESULT_OK);
    assert(vp_pid_step(&pid, 0.0f, 0.0f, 0.01f, &output) == VP_RESULT_OK);
    assert(vp_pid_step(&pid, 0.0f, 0.1f, 0.01f, &output) == VP_RESULT_OK);
    assert(output.output < 0.0f);
    assert(vp_pid_set_hold(&pid, true) == VP_RESULT_OK);
    assert(vp_pid_step(&pid, 10.0f, -10.0f, 0.01f, &output) == VP_RESULT_OK);
    assert(output.held);
    assert(output.output == pid.last_output);
    assert(vp_pid_set_hold(&pid, false) == VP_RESULT_OK);
    assert(vp_pid_track_output(&pid, 0.25f) == VP_RESULT_OK);
    assert(fabsf(pid.last_output - 0.25f) < 0.00001f);
    assert(vp_pid_apply_tracking_feedback(&pid, 0.1f, 0.01f) ==
           VP_RESULT_OK);
    assert(pid.downstream_limited);
    assert(vp_pid_reset(&pid) == VP_RESULT_OK);
    assert(pid.integrator == 0.0f && !pid.has_previous_measurement &&
           !pid.downstream_limited);
}

static void test_invalid_config_and_dt(void)
{
    vp_pid_t pid;
    vp_pid_output_t output;
    vp_pid_config_t config = test_config();
    config.output_minimum = 2.0f;
    config.output_maximum = -2.0f;
    assert(vp_pid_initialize(&config, &pid) == VP_RESULT_INVALID_ARGUMENT);
    config = test_config();
    assert(vp_pid_initialize(&config, &pid) == VP_RESULT_OK);
    assert(vp_pid_set_enabled(&pid, true) == VP_RESULT_OK);
    assert(vp_pid_step(&pid, 1.0f, 0.0f, 0.0f, &output) ==
           VP_RESULT_DATA_INVALID);
}

int main(void)
{
    test_disabled_enable_and_proportional_output();
    test_output_limit_anti_windup_and_recovery();
    test_derivative_hold_tracking_and_reset();
    test_invalid_config_and_dt();
    return 0;
}
