#include <assert.h>
#include <math.h>
#include <string.h>
#include "altitude_controller.h"

static vp_altitude_controller_t make_controller(void)
{
    const vp_pid_config_t altitude_pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.05f,
        -100.0f, 100.0f, -2.0f, 2.0f,
    };
    const vp_pid_config_t velocity_pid = {
        2.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.05f,
        -100.0f, 100.0f, -2.0f, 2.0f,
    };
    const vp_altitude_controller_config_t config = {
        altitude_pid, velocity_pid, 1.5f, 2.0f,
    };
    vp_altitude_controller_t controller;
    assert(vp_altitude_controller_initialize(&config, &controller) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(&controller, true) ==
           VP_RESULT_OK);
    return controller;
}

static void assert_controller_state_equal(
    const vp_altitude_controller_t *left,
    const vp_altitude_controller_t *right)
{
    assert(left->altitude.integrator == right->altitude.integrator);
    assert(left->altitude.derivative == right->altitude.derivative);
    assert(left->altitude.previous_measurement ==
           right->altitude.previous_measurement);
    assert(left->altitude.last_output == right->altitude.last_output);
    assert(left->altitude.has_previous_measurement ==
           right->altitude.has_previous_measurement);
    assert(left->vertical_velocity.integrator ==
           right->vertical_velocity.integrator);
    assert(left->vertical_velocity.derivative ==
           right->vertical_velocity.derivative);
    assert(left->vertical_velocity.previous_measurement ==
           right->vertical_velocity.previous_measurement);
    assert(left->vertical_velocity.last_output ==
           right->vertical_velocity.last_output);
    assert(left->vertical_velocity.has_previous_measurement ==
           right->vertical_velocity.has_previous_measurement);
}

static void test_cascade_sign_and_limits(void)
{
    vp_altitude_controller_t controller = make_controller();
    vp_altitude_controller_output_t output;

    assert(vp_altitude_controller_step(&controller, 1.0f, 0.0f, 0.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_OK);
    assert(fabsf(output.vertical_velocity_setpoint_m_s - 1.0f) < 0.00001f);
    assert(fabsf(output.vertical_acceleration_setpoint_m_s2 - 2.0f) <
           0.00001f);

    assert(vp_altitude_controller_step(&controller, 0.0f, 1.0f, 0.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_OK);
    assert(fabsf(output.vertical_velocity_setpoint_m_s + 1.0f) < 0.00001f);
    assert(fabsf(output.vertical_acceleration_setpoint_m_s2 + 2.0f) <
           0.00001f);

    assert(vp_altitude_controller_step(&controller, 4.0f, 0.0f, 0.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_OK);
    assert(output.vertical_velocity_limited);
    assert(output.vertical_acceleration_limited);
    assert(output.vertical_velocity_setpoint_m_s == 1.5f);
    assert(output.vertical_acceleration_setpoint_m_s2 == 2.0f);
}

static void test_health_gating_and_atomic_state(void)
{
    vp_altitude_controller_t controller = make_controller();
    const vp_altitude_controller_t original = controller;
    vp_altitude_controller_output_t output;

    memset(&output, 0xA5, sizeof(output));
    assert(vp_altitude_controller_step(&controller, 1.0f, 0.0f, 0.0f,
                                       false, true, 0.01f, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.vertical_velocity_setpoint_m_s == 0.0f);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);
    assert_controller_state_equal(&controller, &original);

    assert(vp_altitude_controller_step(&controller, 1.0f, 0.0f, 0.0f,
                                       true, false, 0.01f, &output) ==
           VP_RESULT_NOT_READY);
    assert_controller_state_equal(&controller, &original);

    assert(vp_altitude_controller_step(&controller, NAN, 0.0f, 0.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert_controller_state_equal(&controller, &original);
}

static void test_disabled_and_tracking_feedback(void)
{
    vp_altitude_controller_t controller = make_controller();
    vp_altitude_controller_output_t output;

    assert(vp_altitude_controller_step(&controller, 1.0f, 0.0f, 0.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_apply_tracking_feedback(
               &controller, 0.5f, 1.0f, 0.01f) == VP_RESULT_OK);
    assert(controller.altitude.downstream_limited);
    assert(controller.vertical_velocity.downstream_limited);
    assert(controller.altitude.integrator < 0.0f);
    assert(controller.vertical_velocity.integrator < 0.0f);
    assert(vp_altitude_controller_apply_tracking_feedback(
               &controller, NAN, 0.0f, 0.01f) ==
           VP_RESULT_INVALID_ARGUMENT);

    assert(vp_altitude_controller_set_hold(&controller, true) == VP_RESULT_OK);
    assert(vp_altitude_controller_step(&controller, 0.0f, 4.0f, 3.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_OK);
    assert(output.vertical_velocity_setpoint_m_s == 1.0f);
    assert(output.vertical_acceleration_setpoint_m_s2 == 2.0f);
    assert(vp_altitude_controller_set_hold(&controller, false) == VP_RESULT_OK);
    assert(vp_altitude_controller_reset(&controller) == VP_RESULT_OK);
    assert(controller.altitude.integrator == 0.0f);
    assert(controller.vertical_velocity.integrator == 0.0f);

    assert(vp_altitude_controller_set_enabled(&controller, false) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_step(&controller, 1.0f, 0.0f, 0.0f,
                                       true, true, 0.01f, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.vertical_velocity_setpoint_m_s == 0.0f);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);
}

int main(void)
{
    test_cascade_sign_and_limits();
    test_health_gating_and_atomic_state();
    test_disabled_and_tracking_feedback();
    return 0;
}
