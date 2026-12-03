#include <assert.h>
#include <math.h>

#include "position_controller.h"

static vp_position_controller_config_t make_config(void)
{
    vp_position_controller_config_t config = {0};
    const vp_pid_config_t pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    unsigned int axis;
    config.maximum_velocity_m_s = 2.0f;
    config.maximum_acceleration_m_s2 = 1.0f;
    for (axis = 0U; axis < VP_POSITION_AXIS_COUNT; ++axis) {
        config.axis[axis] = pid;
    }
    return config;
}

static void test_velocity_and_acceleration_bounds(void)
{
    vp_position_controller_t controller;
    vp_position_controller_output_t output;
    const vp_position_controller_config_t config = make_config();
    assert(vp_position_controller_initialize(&config, &controller) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_position_controller_step(&controller, (vp_vec3f_t){100.0f, 100.0f, 0.0f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.1f, &output) == VP_RESULT_OK);
    assert(output.velocity_magnitude_limited);
    assert(output.acceleration_slew_limited);
    assert(fabsf(output.velocity_setpoint_ned_m_s.x) <= 0.10001f);
    assert(output.velocity_setpoint_ned_m_s.x > 0.0f);
}

static void test_hold_and_invalid_dt(void)
{
    vp_position_controller_t controller;
    vp_position_controller_output_t output;
    const vp_position_controller_config_t config = make_config();
    assert(vp_position_controller_initialize(&config, &controller) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_position_controller_set_hold(&controller, true) == VP_RESULT_OK);
    assert(vp_position_controller_step(&controller, (vp_vec3f_t){1.0f, 0.0f, 0.0f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.01f, &output) == VP_RESULT_OK);
    assert(output.velocity_setpoint_ned_m_s.x == 0.0f);
    assert(vp_position_controller_step(&controller, (vp_vec3f_t){0},
                                       (vp_vec3f_t){0}, 0.0f, &output) ==
           VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_velocity_and_acceleration_bounds();
    test_hold_and_invalid_dt();
    return 0;
}
