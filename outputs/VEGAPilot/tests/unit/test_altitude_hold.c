#include <assert.h>

#include "altitude_hold.h"

static vp_altitude_controller_config_t test_config(void)
{
    vp_altitude_controller_config_t config = {0};
    config.altitude.kp = 1.0f;
    config.altitude.minimum_dt_s = 0.001f;
    config.altitude.maximum_dt_s = 0.1f;
    config.altitude.output_minimum = -1.0f;
    config.altitude.output_maximum = 1.0f;
    config.altitude.integrator_minimum = -1.0f;
    config.altitude.integrator_maximum = 1.0f;
    config.vertical_velocity.kp = 1.0f;
    config.vertical_velocity.minimum_dt_s = 0.001f;
    config.vertical_velocity.maximum_dt_s = 0.1f;
    config.vertical_velocity.output_minimum = -1.0f;
    config.vertical_velocity.output_maximum = 1.0f;
    config.vertical_velocity.integrator_minimum = -1.0f;
    config.vertical_velocity.integrator_maximum = 1.0f;
    config.maximum_vertical_velocity_m_s = 2.0f;
    config.maximum_vertical_acceleration_m_s2 = 3.0f;
    return config;
}

static void test_capture_run_target_and_exit(void)
{
    vp_altitude_hold_t hold;
    vp_altitude_controller_output_t output;
    vp_altitude_controller_config_t config = test_config();

    assert(vp_altitude_hold_initialize(&config, &hold) == VP_RESULT_OK);
    assert(vp_altitude_hold_step(&hold, 12.0f, 0.0f, true, true, 0.01f,
                                 &output) == VP_RESULT_NOT_READY);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);

    assert(vp_altitude_hold_capture(&hold, 12.0f, true, true) == VP_RESULT_OK);
    assert(hold.reference_valid);
    assert(hold.hold_altitude_m == 12.0f);
    assert(vp_altitude_hold_step(&hold, 12.0f, 0.0f, true, true, 0.01f,
                                 &output) == VP_RESULT_OK);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);

    assert(vp_altitude_hold_set_target(&hold, 13.0f) == VP_RESULT_OK);
    assert(vp_altitude_hold_step(&hold, 12.0f, 0.0f, true, true, 0.01f,
                                 &output) == VP_RESULT_OK);
    assert(output.vertical_acceleration_setpoint_m_s2 > 0.0f);

    assert(vp_altitude_hold_capture(&hold, 99.0f, false, true) ==
           VP_RESULT_NOT_READY);
    assert(hold.hold_altitude_m == 13.0f);
    assert(vp_altitude_hold_step(&hold, 12.0f, 0.0f, false, true, 0.01f,
                                 &output) == VP_RESULT_NOT_READY);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);

    assert(vp_altitude_hold_exit(&hold) == VP_RESULT_OK);
    assert(!hold.reference_valid);
    assert(vp_altitude_hold_step(&hold, 12.0f, 0.0f, true, true, 0.01f,
                                 &output) == VP_RESULT_NOT_READY);
}

int main(void)
{
    test_capture_run_target_and_exit();
    return 0;
}
