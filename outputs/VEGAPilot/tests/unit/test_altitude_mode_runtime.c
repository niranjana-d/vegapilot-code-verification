#include <assert.h>

#include "altitude_mode_runtime.h"

static vp_altitude_mode_runtime_config_t runtime_config(void)
{
    vp_altitude_mode_runtime_config_t config = {0};
    config.controller.altitude.kp = 1.0f;
    config.controller.altitude.minimum_dt_s = 0.001f;
    config.controller.altitude.maximum_dt_s = 0.1f;
    config.controller.altitude.integrator_minimum = -1.0f;
    config.controller.altitude.integrator_maximum = 1.0f;
    config.controller.vertical_velocity.kp = 1.0f;
    config.controller.vertical_velocity.minimum_dt_s = 0.001f;
    config.controller.vertical_velocity.maximum_dt_s = 0.1f;
    config.controller.vertical_velocity.integrator_minimum = -1.0f;
    config.controller.vertical_velocity.integrator_maximum = 1.0f;
    config.controller.maximum_vertical_velocity_m_s = 2.0f;
    config.controller.maximum_vertical_acceleration_m_s2 = 3.0f;
    config.setpoint.maximum_climb_rate_m_s = 2.0f;
    config.setpoint.command_deadband = 0.1f;
    config.setpoint.minimum_altitude_m = 0.0f;
    config.setpoint.maximum_altitude_m = 50.0f;
    config.setpoint.maximum_update_dt_s = 0.1f;
    config.throttle.minimum = 0.0f;
    config.throttle.neutral = 0.5f;
    config.throttle.maximum = 1.0f;
    return config;
}

static vp_flight_readiness_t ready_snapshot(void)
{
    vp_flight_readiness_t readiness = {0};
    readiness.imu_healthy = true;
    readiness.estimator_initialized = true;
    readiness.estimator_valid = true;
    readiness.attitude_valid = true;
    readiness.receiver_valid = true;
    readiness.receiver_fresh = true;
    readiness.control_input_valid = true;
    readiness.battery_valid = true;
    readiness.altitude_valid = true;
    readiness.vertical_state_valid = true;
    readiness.navigation_valid = true;
    readiness.ekf_position_valid = true;
    readiness.home_valid = true;
    readiness.mission_committed = true;
    readiness.mission_executor_ready = true;
    readiness.rtl_guidance_ready = true;
    readiness.land_guidance_ready = true;
    readiness.controllers_healthy = true;
    readiness.actuator_healthy = true;
    readiness.esc_ready = true;
    readiness.parameters_valid = true;
    readiness.timing_healthy = true;
    return readiness;
}

static void test_altitude_mode_lifecycle(void)
{
    vp_altitude_mode_runtime_t runtime;
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_receiver_health_snapshot_t receiver_health = {0};
    vp_receiver_sample_t receiver_sample = {0};
    vp_flight_mode_transition_t transition;
    vp_altitude_controller_output_t output;
    vp_altitude_mode_runtime_config_t config = runtime_config();
    uint32_t failures = 0U;

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_step(&runtime, 10.0f, 0.0f, true, true,
                                         0.01f, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);

    assert(vp_altitude_mode_runtime_select(&runtime, VP_FLIGHT_MODE_ALT_HOLD,
                                           &readiness, 10.0f, &transition) ==
           VP_RESULT_OK);
    assert(transition.capture_altitude_on_entry);
    assert(runtime.altitude_hold.hold_altitude_m == 10.0f);

    assert(vp_altitude_mode_runtime_arm(&runtime, &readiness, 11.0f,
                                        &failures) == VP_RESULT_OK);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
    assert(runtime.altitude_hold.hold_altitude_m == 11.0f);
    assert(vp_altitude_mode_runtime_step(&runtime, 11.0f, 0.0f, true, true,
                                         0.01f, &output) == VP_RESULT_OK);
    assert(output.vertical_acceleration_setpoint_m_s2 == 0.0f);
    assert(vp_altitude_mode_runtime_set_target(&runtime, 12.0f) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_update_vertical_command(
               &runtime, 0.05f, 0.1f) == VP_RESULT_OK);
    assert(runtime.altitude_setpoint.desired_altitude_m == 12.0f);
    assert(vp_altitude_mode_runtime_update_vertical_command(
               &runtime, 1.0f, 0.1f) == VP_RESULT_OK);
    assert(runtime.altitude_setpoint.desired_altitude_m > 12.19f);
    assert(runtime.altitude_setpoint.desired_altitude_m < 12.21f);
    assert(vp_altitude_mode_runtime_update_vertical_command(
               &runtime, -1.0f, 0.1f) == VP_RESULT_OK);
    assert(runtime.altitude_setpoint.desired_altitude_m > 11.99f);
    assert(runtime.altitude_setpoint.desired_altitude_m < 12.01f);
    assert(vp_altitude_mode_runtime_update_vertical_command(
               &runtime, 1.1f, 0.1f) == VP_RESULT_DATA_INVALID);
    assert(vp_altitude_mode_runtime_update_vertical_command(
               &runtime, 1.0f, 0.2f) == VP_RESULT_DATA_INVALID);
    assert(vp_altitude_mode_runtime_set_target(&runtime, 51.0f) ==
           VP_RESULT_DATA_INVALID);
    assert(runtime.altitude_setpoint.desired_altitude_m > 11.99f);
    assert(runtime.altitude_setpoint.desired_altitude_m < 12.01f);

    receiver_health.receiver_valid = true;
    receiver_health.receiver_fresh = true;
    receiver_health.receiver_healthy = true;
    receiver_health.control_input_valid = true;
    receiver_health.valid_fields = VP_RC_HAS_THROTTLE;
    receiver_health.sample_time_us = 700U;
    receiver_sample.sample_time_us = 700U;
    receiver_sample.timestamp_valid = true;
    receiver_sample.valid_fields = VP_RC_HAS_THROTTLE;
    receiver_sample.throttle = 1.0f;
    receiver_sample.source_valid = true;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_OK);
    assert(runtime.altitude_setpoint.desired_altitude_m > 12.19f);
    receiver_sample.receiver_failsafe_valid = true;
    receiver_sample.receiver_failsafe = true;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_NOT_READY);
    receiver_sample.receiver_failsafe = false;
    receiver_sample.receiver_failsafe_valid = false;
    {
        const float prior_target = runtime.altitude_setpoint.desired_altitude_m;
        receiver_sample.sample_time_us = 801U;
        assert(vp_altitude_mode_runtime_update_receiver(
                   &runtime, &receiver_sample, &receiver_health, 0.1f) ==
               VP_RESULT_NOT_READY);
        assert(runtime.altitude_setpoint.desired_altitude_m == prior_target);
        receiver_sample.sample_time_us = 700U;
    }
    receiver_sample.sample_time_us = 800U;
    receiver_health.sample_time_us = 800U;
    receiver_sample.throttle = 0.0f;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_OK);
    assert(runtime.altitude_setpoint.desired_altitude_m > 11.99f);
    assert(runtime.altitude_setpoint.desired_altitude_m < 12.01f);
    receiver_health.receiver_healthy = false;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_NOT_READY);
    receiver_health.receiver_healthy = true;
    receiver_sample.valid_fields = 0U;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_NOT_READY);
    receiver_sample.valid_fields = VP_RC_HAS_THROTTLE;
    receiver_sample.throttle = 1.01f;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_DATA_INVALID);
    receiver_sample.throttle = 0.0f;
    runtime.throttle_calibration.inverted = true;
    assert(vp_altitude_mode_runtime_update_receiver(
               &runtime, &receiver_sample, &receiver_health, 0.1f) ==
           VP_RESULT_OK);
    assert(runtime.altitude_setpoint.desired_altitude_m > 12.19f);
    runtime.throttle_calibration.inverted = false;
    assert(vp_altitude_mode_runtime_step(&runtime, 11.0f, 0.0f, true, true,
                                         0.01f, &output) == VP_RESULT_OK);
    assert(output.vertical_acceleration_setpoint_m_s2 > 0.0f);

    assert(vp_altitude_mode_runtime_disarm(&runtime) == VP_RESULT_OK);
    assert(!runtime.altitude_hold.reference_valid);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(vp_altitude_mode_runtime_step(&runtime, 11.0f, 0.0f, true, true,
                                         0.01f, &output) ==
           VP_RESULT_NOT_READY);

    readiness.altitude_valid = false;
    assert(vp_altitude_mode_runtime_select(&runtime, VP_FLIGHT_MODE_ALT_HOLD,
                                           &readiness, 11.0f, &transition) ==
           VP_RESULT_NOT_READY);
    assert(!transition.capture_altitude_on_entry);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);
}

int main(void)
{
    test_altitude_mode_lifecycle();
    return 0;
}
