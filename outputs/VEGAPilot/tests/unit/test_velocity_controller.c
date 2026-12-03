#include <assert.h>
#include <math.h>

#include "velocity_controller.h"

static vp_velocity_controller_t make_controller(void)
{
    vp_velocity_controller_config_t config;
    vp_pid_config_t pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.05f,
        -99.0f, 99.0f, -2.0f, 2.0f,
    };
    vp_velocity_controller_t controller;
    uint32_t axis;
    config.maximum_velocity_m_s = 2.0f;
    config.maximum_acceleration_m_s2 = 1.0f;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        config.axis[axis] = pid;
    }
    assert(vp_velocity_controller_initialize(&config, &controller) ==
           VP_RESULT_OK);
    assert(vp_velocity_controller_set_enabled(&controller, true) ==
           VP_RESULT_OK);
    return controller;
}

static void test_velocity_and_acceleration_magnitude_limits(void)
{
    vp_velocity_controller_t controller = make_controller();
    vp_velocity_controller_output_t output;
    assert(vp_velocity_controller_step(&controller,
                                       (vp_vec3f_t){10.0f, 0.0f, 0.0f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.01f, &output) == VP_RESULT_OK);
    assert(output.velocity_limited);
    assert(!output.acceleration_magnitude_limited);
    assert(output.velocity_setpoint_ned_m_s.x == 2.0f);
    assert(output.acceleration_setpoint_ned_m_s2.x == 1.0f);
    assert(output.acceleration_limited_axes == VP_ACCEL_LIMITED_NORTH);
}

static void test_radial_acceleration_limit(void)
{
    vp_velocity_controller_t controller = make_controller();
    vp_velocity_controller_output_t output;
    assert(vp_velocity_controller_step(&controller,
                                       (vp_vec3f_t){1.0f, 1.0f, 0.0f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.01f, &output) == VP_RESULT_OK);
    assert(output.acceleration_magnitude_limited);
    assert(fabsf(output.acceleration_setpoint_ned_m_s2.x - 0.7071067f) <
           0.0001f);
    assert(fabsf(output.acceleration_setpoint_ned_m_s2.y - 0.7071067f) <
           0.0001f);
    assert(output.acceleration_limited_axes ==
           (VP_ACCEL_LIMITED_NORTH | VP_ACCEL_LIMITED_EAST));
}

static void test_ned_components_and_feedback(void)
{
    vp_velocity_controller_t controller = make_controller();
    vp_velocity_controller_output_t output;
    assert(vp_velocity_controller_step(&controller,
                                       (vp_vec3f_t){0.5f, 0.0f, -0.5f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.01f, &output) == VP_RESULT_OK);
    assert(fabsf(output.acceleration_setpoint_ned_m_s2.x - 0.5f) < 0.00001f);
    assert(fabsf(output.acceleration_setpoint_ned_m_s2.z + 0.5f) < 0.00001f);
    assert(vp_velocity_controller_apply_tracking_feedback(
               &controller, (vp_vec3f_t){0.2f, 0.0f, -0.2f}, 0.01f) ==
           VP_RESULT_OK);
}

static void test_disabled_and_invalid_inputs(void)
{
    vp_velocity_controller_t controller = make_controller();
    vp_velocity_controller_output_t output;
    assert(vp_velocity_controller_set_enabled(&controller, false) ==
           VP_RESULT_OK);
    assert(vp_velocity_controller_step(&controller,
                                       (vp_vec3f_t){1.0f, 0.0f, 0.0f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.01f, &output) == VP_RESULT_NOT_READY);
    assert(output.acceleration_setpoint_ned_m_s2.x == 0.0f);
    assert(vp_velocity_controller_set_enabled(&controller, true) ==
           VP_RESULT_OK);
    assert(vp_velocity_controller_step(&controller,
                                       (vp_vec3f_t){NAN, 0.0f, 0.0f},
                                       (vp_vec3f_t){0.0f, 0.0f, 0.0f},
                                       0.01f, &output) ==
           VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_velocity_and_acceleration_magnitude_limits();
    test_radial_acceleration_limit();
    test_ned_components_and_feedback();
    test_disabled_and_invalid_inputs();
    return 0;
}
