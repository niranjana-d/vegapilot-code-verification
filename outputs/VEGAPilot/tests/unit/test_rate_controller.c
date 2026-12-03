#include <assert.h>
#include <math.h>

#include "rate_controller.h"

static vp_rate_controller_config_t test_config(void)
{
    vp_rate_controller_config_t config;
    uint32_t axis;
    const vp_pid_config_t pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.05f,
        -0.5f, 0.5f, -0.2f, 0.2f,
    };
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        config.axis[axis] = pid;
    }
    config.axis[VP_RATE_AXIS_PITCH].kp = 2.0f;
    config.axis[VP_RATE_AXIS_YAW].kp = 0.5f;
    return config;
}

static void test_three_axis_output_and_limits(void)
{
    vp_rate_controller_t controller;
    vp_rate_controller_output_t output;
    const vp_rate_controller_config_t config = test_config();
    assert(vp_rate_controller_initialize(&config, &controller) == VP_RESULT_OK);
    assert(vp_rate_controller_step(&controller, (vp_vec3f_t){1.0f, 1.0f, -2.0f},
                                   (vp_vec3f_t){0.0f, 0.0f, 0.0f}, 0.01f,
                                   &output) == VP_RESULT_NOT_READY);
    assert(output.control_effort.x == 0.0f && output.control_effort.y == 0.0f &&
           output.control_effort.z == 0.0f);
    assert(vp_rate_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_rate_controller_step(&controller, (vp_vec3f_t){1.0f, 1.0f, -2.0f},
                                   (vp_vec3f_t){0.0f, 0.0f, 0.0f}, 0.01f,
                                   &output) == VP_RESULT_OK);
    assert(fabsf(output.control_effort.x - 0.5f) < 0.00001f);
    assert(fabsf(output.control_effort.y - 0.5f) < 0.00001f);
    assert(fabsf(output.control_effort.z + 0.5f) < 0.00001f);
    assert(output.saturated_axes == (VP_RATE_LIMITED_ROLL |
                                     VP_RATE_LIMITED_PITCH |
                                     VP_RATE_LIMITED_YAW));
}

static void test_atomic_invalid_dt_hold_and_reset(void)
{
    vp_rate_controller_t controller;
    vp_rate_controller_output_t output;
    const vp_rate_controller_config_t config = test_config();
    assert(vp_rate_controller_initialize(&config, &controller) == VP_RESULT_OK);
    assert(vp_rate_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_rate_controller_step(&controller, (vp_vec3f_t){0.1f, 0.2f, 0.3f},
                                   (vp_vec3f_t){0.0f, 0.0f, 0.0f}, 0.01f,
                                   &output) == VP_RESULT_OK);
    {
        const float old_roll_integrator = controller.axis[VP_RATE_AXIS_ROLL].integrator;
        assert(vp_rate_controller_step(&controller,
                                       (vp_vec3f_t){0.2f, 0.2f, 0.2f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f}, 0.1f,
                                       &output) == VP_RESULT_DATA_INVALID);
        assert(controller.axis[VP_RATE_AXIS_ROLL].integrator ==
               old_roll_integrator);
    }
    assert(vp_rate_controller_set_hold(&controller, true) == VP_RESULT_OK);
    assert(vp_rate_controller_step(&controller, (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                   (vp_vec3f_t){0.0f, 0.0f, 0.0f}, 0.01f,
                                   &output) == VP_RESULT_OK);
    assert(output.axis_output[VP_RATE_AXIS_ROLL].held);
    assert(vp_rate_controller_reset(&controller) == VP_RESULT_OK);
}

int main(void)
{
    test_three_axis_output_and_limits();
    test_atomic_invalid_dt_hold_and_reset();
    return 0;
}
