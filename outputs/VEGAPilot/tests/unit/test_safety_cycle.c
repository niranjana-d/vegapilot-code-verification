#include <assert.h>
#include <stddef.h>

#include "battery_health.h"
#include "landing_confirmation_binding.h"
#include "flight_control_safety_runtime_binding.h"
#include "safety_cycle.h"

typedef struct {
    vp_result_t safe_result;
    vp_result_t write_result;
    uint32_t safe_calls;
    uint32_t writes;
} fake_actuator_t;

static vp_result_t fake_actuator_initialize(void *context)
{
    (void)context;
    return VP_RESULT_OK;
}

static vp_result_t fake_actuator_write(
    void *context,
    const vp_actuator_command_t *command)
{
    fake_actuator_t *fake = (fake_actuator_t *)context;
    (void)command;
    fake->writes++;
    return fake->write_result;
}

static vp_result_t fake_actuator_force_safe(void *context)
{
    fake_actuator_t *fake = (fake_actuator_t *)context;
    fake->safe_calls++;
    return fake->safe_result;
}

static vp_actuator_interface_t fake_actuator_interface(
    fake_actuator_t *fake)
{
    vp_actuator_interface_t interface = {0};
    interface.context = fake;
    interface.initialize = fake_actuator_initialize;
    interface.write = fake_actuator_write;
    interface.force_safe = fake_actuator_force_safe;
    return interface;
}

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

static vp_flight_readiness_t readiness(void)
{
    vp_flight_readiness_t value = {0};
    value.imu_healthy = true;
    value.estimator_initialized = true;
    value.estimator_valid = true;
    value.attitude_valid = true;
    value.receiver_valid = true;
    value.receiver_fresh = true;
    value.control_input_valid = true;
    value.battery_valid = true;
    value.altitude_valid = true;
    value.vertical_state_valid = true;
    value.navigation_valid = true;
    value.ekf_position_valid = true;
    value.home_valid = true;
    value.mission_committed = true;
    value.mission_executor_ready = true;
    value.rtl_guidance_ready = true;
    value.land_guidance_ready = true;
    value.controllers_healthy = true;
    value.actuator_healthy = true;
    value.esc_ready = true;
    value.parameters_valid = true;
    value.timing_healthy = true;
    return value;
}

static void initialize_alt_hold_runtime(
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *readiness)
{
    vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_mode_transition_t transition;
    uint32_t failures = 0U;
    assert(vp_altitude_mode_runtime_initialize(&config, runtime) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_select(runtime, VP_FLIGHT_MODE_ALT_HOLD,
                                           readiness, 10.0f, &transition) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_arm(runtime, readiness, 10.0f,
                                        &failures) == VP_RESULT_OK);
}

static vp_failsafe_input_t failsafe_input(void)
{
    vp_failsafe_input_t input = {0};
    input.estimator_valid = true;
    input.attitude_valid = true;
    input.gnss_valid = true;
    input.altitude_valid = true;
    input.vertical_state_valid = true;
    input.land_guidance_ready = true;
    input.controllers_healthy = true;
    input.actuator_healthy = true;
    input.battery_state = VP_FAILSAFE_BATTERY_VALID;
    return input;
}

static vp_receiver_health_snapshot_t healthy_receiver(void)
{
    vp_receiver_health_snapshot_t receiver = {0};
    receiver.receiver_valid = true;
    receiver.receiver_fresh = true;
    receiver.receiver_healthy = true;
    receiver.control_input_valid = true;
    return receiver;
}

static vp_result_t test_map_acceleration(void *context, float acceleration,
                                         float *out_collective)
{
    if (context == NULL || out_collective == NULL) return VP_RESULT_INVALID_ARGUMENT;
    *out_collective = acceleration * *(const float *)context;
    return VP_RESULT_OK;
}

static vp_result_t test_acceleration_from_collective(
    void *context, float collective, float *out_acceleration)
{
    if (context == NULL || out_acceleration == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_acceleration = collective / *(const float *)context;
    return VP_RESULT_OK;
}

static vp_flight_control_safety_runtime_binding_config_t control_safety_config(
    float *thrust_scale)
{
    vp_flight_control_safety_runtime_binding_config_t config = {0};
    vp_flight_control_dispatch_config_t *dispatch =
        &config.control.control_dispatch;
    uint32_t axis;
    dispatch->stabilize.manual_control_limits.maximum_sample_age_us = 100U;
    dispatch->stabilize.manual_control_limits.maximum_roll_rad = 0.5f;
    dispatch->stabilize.manual_control_limits.maximum_pitch_rad = 0.5f;
    dispatch->stabilize.manual_control_limits.maximum_yaw_rate_rad_s = 1.0f;
    dispatch->stabilize.manual_control_limits.minimum_throttle = 0.05f;
    dispatch->stabilize.manual_control_limits.maximum_throttle = 0.95f;
    dispatch->stabilize.manual_control_limits.roll_sign = 1.0f;
    dispatch->stabilize.manual_control_limits.pitch_sign = 1.0f;
    dispatch->stabilize.manual_control_limits.yaw_sign = 1.0f;
    dispatch->stabilize.minimum_dt_s = 0.001f;
    dispatch->stabilize.maximum_dt_s = 0.05f;
    dispatch->stabilize.attitude_controller.rate_gain_per_rad =
        (vp_vec3f_t){1.0f, 1.0f, 1.0f};
    dispatch->stabilize.attitude_controller.maximum_rate_body_frd_rad_s =
        (vp_vec3f_t){3.0f, 3.0f, 2.0f};
    dispatch->stabilize.attitude_controller.minimum_quaternion_norm = 0.001f;
    dispatch->autonomous.minimum_dt_s = 0.001f;
    dispatch->autonomous.maximum_dt_s = 0.05f;
    dispatch->autonomous.acceleration_to_attitude.gravity_m_s2 = 9.81f;
    dispatch->autonomous.acceleration_to_attitude.maximum_tilt_rad = 0.6f;
    dispatch->autonomous.acceleration_to_attitude
        .minimum_vertical_thrust_acceleration_m_s2 = 0.5f;
    dispatch->autonomous.acceleration_to_attitude.minimum_quaternion_norm =
        0.001f;
    dispatch->autonomous.acceleration_to_attitude.map_thrust_acceleration =
        test_map_acceleration;
    dispatch->autonomous.acceleration_to_attitude
        .get_thrust_acceleration_for_collective =
        test_acceleration_from_collective;
    dispatch->autonomous.acceleration_to_attitude.thrust_map_context =
        thrust_scale;
    dispatch->autonomous.attitude_controller.rate_gain_per_rad =
        (vp_vec3f_t){2.0f, 2.0f, 1.0f};
    dispatch->autonomous.attitude_controller.maximum_rate_body_frd_rad_s =
        (vp_vec3f_t){3.0f, 3.0f, 2.0f};
    dispatch->autonomous.attitude_controller.minimum_quaternion_norm = 0.001f;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        vp_pid_config_t pid = {0};
        pid.kp = 0.2f;
        pid.ki = 0.1f;
        pid.anti_windup_gain = 1.0f;
        pid.minimum_dt_s = 0.001f;
        pid.maximum_dt_s = 0.1f;
        pid.output_minimum = -1.0f;
        pid.output_maximum = 1.0f;
        pid.integrator_minimum = -0.5f;
        pid.integrator_maximum = 0.5f;
        dispatch->stabilize.rate_controller.axis[axis] = pid;
        dispatch->autonomous.rate_controller.axis[axis] = pid;
    }
    config.control.autonomous_setpoint.return_velocity_controller
        .maximum_velocity_m_s = 5.0f;
    config.control.autonomous_setpoint.return_velocity_controller
        .maximum_acceleration_m_s2 = 4.0f;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        vp_pid_config_t *pid = &config.control.autonomous_setpoint
                                    .return_velocity_controller.axis[axis];
        pid->kp = 1.0f;
        pid->anti_windup_gain = 1.0f;
        pid->minimum_dt_s = 0.001f;
        pid->maximum_dt_s = 0.1f;
        pid->output_minimum = -4.0f;
        pid->output_maximum = 4.0f;
        pid->integrator_minimum = -1.0f;
        pid->integrator_maximum = 1.0f;
    }
    return config;
}

static void test_control_safety_runtime_applies_failsafe_before_control(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_mission_config_t mission_config = {5U, 10000U};
    float thrust_scale = 0.05f;
    vp_flight_control_safety_runtime_binding_config_t config =
        control_safety_config(&thrust_scale);
    vp_flight_control_safety_runtime_binding_t binding;
    vp_flight_control_safety_runtime_binding_input_t input = {0};
    vp_flight_control_safety_runtime_binding_output_t output = {0};
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t current_failsafe_input = failsafe_input();
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_mission_t mission;
    vp_actuator_output_t actuator_output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    initialize_alt_hold_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &actuator_output) ==
           VP_RESULT_OK);
    assert(vp_flight_control_safety_runtime_binding_initialize(
               &config, &binding) == VP_RESULT_OK);
    fake.safe_result = VP_RESULT_IO_ERROR;
    receiver.receiver_valid = false;
    receiver.receiver_fresh = false;
    receiver.receiver_healthy = false;
    receiver.control_input_valid = false;
    input.receiver_snapshot = &receiver;
    input.base_readiness = &ready;
    input.control.actuator_output = &actuator_output;
    input.control.failsafe_input = &current_failsafe_input;
    input.mode_runtime = &runtime;
    input.failsafe = &failsafe;
    input.mission = &mission;
    input.current_altitude_m = 10.0f;

    assert(vp_flight_control_safety_runtime_binding_step(
               &binding, &input, &output) == VP_RESULT_IO_ERROR);
    assert(output.safety_status == VP_RESULT_OK);
    assert(output.safety.action_event.mode_transition_applied);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_LAND);
    assert(output.control_skipped_for_safety);
    assert(output.control_status == VP_RESULT_NOT_READY);
    assert(fake.writes == 0U);
    assert(fake.safe_calls == 2U);
    assert(actuator_output.state == VP_ACTUATOR_OUTPUT_FAULT);
    assert(!current_failsafe_input.actuator_healthy);
    assert(current_failsafe_input.critical_control_failure);
}

static void initialize_auto_runtime(
    vp_altitude_mode_runtime_t *runtime,
    const vp_flight_readiness_t *ready);

static void test_control_fault_is_rechecked_and_blocks_in_same_tick(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_mission_config_t mission_config = {5U, 10000U};
    float thrust_scale = 0.05f;
    vp_flight_control_safety_runtime_binding_config_t config =
        control_safety_config(&thrust_scale);
    vp_flight_control_safety_runtime_binding_t binding;
    vp_flight_control_safety_runtime_binding_input_t input = {0};
    vp_flight_control_safety_runtime_binding_output_t output = {0};
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t current_failsafe_input = failsafe_input();
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_mission_t mission;
    vp_actuator_output_t actuator_output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    initialize_auto_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &actuator_output) ==
           VP_RESULT_OK);
    assert(vp_flight_control_safety_runtime_binding_initialize(
               &config, &binding) == VP_RESULT_OK);
    input.receiver_snapshot = &receiver;
    input.base_readiness = &ready;
    input.control.actuator_output = &actuator_output;
    input.control.failsafe_input = &current_failsafe_input;
    input.mode_runtime = &runtime;
    input.failsafe = &failsafe;
    input.mission = &mission;
    input.current_altitude_m = 10.0f;

    assert(vp_flight_control_safety_runtime_binding_step(
               &binding, &input, &output) == VP_RESULT_NOT_READY);
    assert(output.safety_rechecked_after_control_fault);
    assert(output.safety_recheck_status == VP_RESULT_OK);
    assert(output.safety.decision.action ==
           VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE);
    assert(output.safety.action_event.block_mode_commands);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_AUTO_MISSION);
    assert(output.control_status == VP_RESULT_NOT_READY);
    assert(current_failsafe_input.critical_control_failure);
    assert(output.control_fault_safe_output_attempted);
    assert(output.control_fault_safe_output_status == VP_RESULT_OK);
    assert(fake.writes == 0U);
    assert(fake.safe_calls >= 2U);
    assert(actuator_output.state == VP_ACTUATOR_OUTPUT_SAFE);
}

static void test_control_safety_runtime_recovers_only_when_disarmed(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    float thrust_scale = 0.05f;
    vp_flight_control_safety_runtime_binding_config_t config =
        control_safety_config(&thrust_scale);
    vp_flight_control_safety_runtime_binding_t binding;
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t current_failsafe_input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_actuator_output_t actuator_output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);
    vp_failsafe_recovery_t recovery = {true, true, true, true, true, true};
    uint32_t safe_calls_before;

    initialize_alt_hold_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    failsafe.critical_latched = true;
    current_failsafe_input.critical_control_failure = true;
    current_failsafe_input.controllers_healthy = false;
    assert(vp_flight_control_safety_runtime_binding_recover(
               &binding, &runtime, &actuator_output, &failsafe,
               &current_failsafe_input, &recovery) == VP_RESULT_NOT_READY);
    assert(fake.safe_calls == 0U);
    assert(failsafe.critical_latched);
    assert(vp_altitude_mode_runtime_disarm(&runtime) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &actuator_output) ==
           VP_RESULT_OK);
    fake.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_force_safe(&actuator_output) ==
           VP_RESULT_IO_ERROR);
    assert(actuator_output.state == VP_ACTUATOR_OUTPUT_FAULT);
    assert(vp_flight_control_safety_runtime_binding_initialize(
               &config, &binding) == VP_RESULT_OK);

    assert(vp_flight_control_safety_runtime_binding_recover(
               &binding, &runtime, &actuator_output, &failsafe,
               &current_failsafe_input, &recovery) == VP_RESULT_IO_ERROR);
    assert(failsafe.critical_latched);
    assert(!current_failsafe_input.actuator_healthy);
    fake.safe_result = VP_RESULT_OK;
    assert(vp_flight_control_safety_runtime_binding_recover(
               &binding, &runtime, &actuator_output, &failsafe,
               &current_failsafe_input, &recovery) == VP_RESULT_OK);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(actuator_output.state == VP_ACTUATOR_OUTPUT_SAFE);
    assert(!failsafe.critical_latched);
    assert(!current_failsafe_input.critical_control_failure);
    assert(current_failsafe_input.actuator_healthy);
    assert(current_failsafe_input.controllers_healthy);
    assert(!binding.control.autonomous_setpoint.mode_valid);
    assert(!binding.control.control_dispatch.mode_valid);

    failsafe.critical_latched = true;
    current_failsafe_input.critical_control_failure = true;
    recovery.safety_conditions_valid = false;
    safe_calls_before = fake.safe_calls;
    assert(vp_flight_control_safety_runtime_binding_recover(
               &binding, &runtime, &actuator_output, &failsafe,
               &current_failsafe_input, &recovery) == VP_RESULT_NOT_READY);
    assert(fake.safe_calls == safe_calls_before);
    assert(failsafe.critical_latched);
}

static void test_receiver_loss_requests_land_and_exits_alt_hold(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t receiver = {0};
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_safety_cycle_output_t cycle = {0};

    initialize_alt_hold_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(runtime.altitude_hold.reference_valid);

    receiver.receiver_valid = false;
    receiver.receiver_fresh = false;
    receiver.receiver_healthy = false;
    receiver.control_input_valid = false;
    assert(vp_safety_cycle_run(&receiver, &ready, &input, &runtime, &failsafe,
                               10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.decision.target_mode == VP_FLIGHT_MODE_LAND);
    assert(cycle.action_event.mode_transition_applied);
    assert(cycle.action_event.transition.previous_mode == VP_FLIGHT_MODE_ALT_HOLD);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_LAND);
    assert(!runtime.altitude_hold.reference_valid);
}

static void test_denied_transition_preserves_runtime_and_decision(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t receiver = {0};
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_safety_cycle_output_t cycle = {0};
    const float prior_reference = 10.0f;

    initialize_alt_hold_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    receiver.receiver_healthy = false;
    receiver.receiver_fresh = false;
    receiver.receiver_valid = false;
    receiver.control_input_valid = false;
    ready.land_guidance_ready = false;

    assert(vp_safety_cycle_run(&receiver, &ready, &input, &runtime, &failsafe,
                               10.0f, &cycle) == VP_RESULT_NOT_READY);
    assert(cycle.decision.target_mode == VP_FLIGHT_MODE_LAND);
    assert(!cycle.action_event.mode_transition_applied);
    assert((cycle.action_event.transition.not_ready_reasons &
            VP_MODE_FAIL_LAND_GUIDANCE) != 0U);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);
    assert(runtime.altitude_hold.reference_valid);
    assert(runtime.altitude_hold.hold_altitude_m == prior_reference);

    {
        vp_failsafe_input_t invalid_input = input;
        vp_safety_cycle_output_t untouched = {0};
        invalid_input.battery_state = (vp_failsafe_battery_state_t)99;
        untouched.readiness.imu_healthy = true;
        untouched.decision.action = VP_FAILSAFE_ACTION_REPORT_WARNING;
        assert(vp_safety_cycle_run(&receiver, &ready, &invalid_input, &runtime,
                                   &failsafe, 10.0f, &untouched) ==
               VP_RESULT_INVALID_ARGUMENT);
        assert(untouched.readiness.imu_healthy);
        assert(untouched.decision.action == VP_FAILSAFE_ACTION_REPORT_WARNING);
        assert(!failsafe.critical_latched);
        assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);
    }
}

static void initialize_landed_runtime(vp_altitude_mode_runtime_t *runtime,
                                      const vp_flight_readiness_t *ready)
{
    vp_flight_mode_transition_t transition;
    initialize_alt_hold_runtime(runtime, ready);
    assert(vp_altitude_mode_runtime_select(runtime, VP_FLIGHT_MODE_LAND,
                                           ready, 10.0f, &transition) ==
           VP_RESULT_OK);
    assert(runtime->modes.safety_state == VP_VEHICLE_ARMED);
    assert(runtime->modes.flight_mode == VP_FLIGHT_MODE_LAND);
}

static void initialize_auto_runtime(vp_altitude_mode_runtime_t *runtime,
                                    const vp_flight_readiness_t *ready)
{
    const vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_mode_transition_t transition;
    uint32_t failures = 0U;

    assert(vp_altitude_mode_runtime_initialize(&config, runtime) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_select(runtime, VP_FLIGHT_MODE_AUTO_MISSION,
                                           ready, 10.0f, &transition) ==
           VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_arm(runtime, ready, 10.0f, &failures) ==
           VP_RESULT_OK);
}

static void initialize_landing_controllers(
    vp_position_controller_t *position,
    vp_altitude_controller_t *altitude)
{
    const vp_pid_config_t position_pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    const vp_position_controller_config_t position_config = {
        {position_pid, position_pid, position_pid}, 1.0f, 0.5f};
    const vp_pid_config_t altitude_pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    const vp_altitude_controller_config_t altitude_config = {
        altitude_pid, altitude_pid, 1.0f, 1.0f};
    assert(vp_position_controller_initialize(&position_config, position) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(position, true) == VP_RESULT_OK);
    assert(vp_altitude_controller_initialize(&altitude_config, altitude) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(altitude, true) == VP_RESULT_OK);
}

static void test_landing_composed_safety_cycle_retries_safe_disarm(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_navigation_config_t navigation_config = {100.0};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_navigation_home_eligibility_t eligibility = {
        true, true, true, true};
    const vp_landing_guidance_config_t landing_config = {
        1.0f, 2.0f, 1.0f, 0.2f, 0.3f, 0.1f, 100U, 20000000U};
    const vp_rtl_guidance_config_t rtl_config = {
        5.0f, 1.0f, 0.5f, 1000000U};
    const vp_estimator_health_binding_config_t estimator_config = {
        100U, 2.0f, 1.0f, 0.5f, 0.5f};
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_battery_health_snapshot_t battery_snapshot = {0};
    vp_mavlink_link_status_t link_status = {0};
    vp_sensor_health_snapshot_t imu_snapshot = {0};
    vp_sensor_health_snapshot_t barometer_snapshot = {0};
    vp_sensor_health_snapshot_t gnss_snapshot = {0};
    vp_ekf_output_t estimator_output = {0};
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_navigation_t navigation;
    vp_rtl_guidance_t rtl;
    vp_landing_guidance_t landing;
    vp_position_controller_t position;
    vp_altitude_controller_t altitude;
    vp_landing_guidance_input_t landing_input = {
        true, true, true, false, {0.5f, 0.0f, -5.0f}, 5.0f, 0.0f,
        0.1f, 100U};
    vp_rtl_guidance_input_t rtl_input = {
        true, true, {0.5f, 0.0f, -5.0f}, 0.1f, 100U};
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    const vp_mission_config_t mission_config = {5U, 10000U};
    vp_mission_t mission;
    vp_rtl_landing_safety_cycle_output_t combined = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    assert(vp_navigation_init(&navigation, &navigation_config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(&navigation, &home, &eligibility) ==
           VP_RESULT_OK);
    assert(vp_rtl_guidance_initialize(&rtl_config, &rtl) == VP_RESULT_OK);
    assert(vp_rtl_guidance_start(&rtl, &navigation,
                                 rtl_input.position_ned_m, 10U) == VP_RESULT_OK);
    assert(vp_landing_guidance_initialize(&landing_config, &landing) ==
           VP_RESULT_OK);
    initialize_landing_controllers(&position, &altitude);
    initialize_landed_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    battery_snapshot.battery_valid = true;
    battery_snapshot.battery_state = VP_BATTERY_STATE_NORMAL;
    link_status.heartbeat_age_valid = true;
    link_status.heartbeat_age_us = 50U;
    gnss_snapshot.status = VP_SENSOR_HEALTH_HEALTHY;
    gnss_snapshot.has_sample = true;
    gnss_snapshot.last_valid_fields = VP_GNSS_HAS_POSITION | VP_GNSS_HAS_FIX;
    imu_snapshot.status = VP_SENSOR_HEALTH_HEALTHY;
    imu_snapshot.has_sample = true;
    imu_snapshot.last_valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    barometer_snapshot.status = VP_SENSOR_HEALTH_HEALTHY;
    barometer_snapshot.has_sample = true;
    barometer_snapshot.last_valid_fields = VP_BAROMETER_HAS_ALTITUDE;
    estimator_output.health = VP_EKF_HEALTH_HEALTHY;
    estimator_output.sample_time_us = 10U;
    estimator_output.nominal.attitude_body_to_ned.w = 1.0f;

    assert(vp_safety_cycle_run_with_rtl_landing_all_health_and_estimator_and_actions(
               &receiver, &battery_snapshot, &link_status, &imu_snapshot,
               &barometer_snapshot, &gnss_snapshot,
               &estimator_config, &estimator_output, 20U,
               &ready, &input,
               &navigation, &rtl, &landing, &position, &altitude, &rtl_input,
               &landing_input, 0.0f, &runtime, &failsafe, &mission, &output,
               10.0f, &combined) ==
           VP_RESULT_OK);
    assert(combined.navigation_status == VP_RESULT_OK);
    assert(combined.safety_cycle_status == VP_RESULT_OK);
    assert(combined.navigation.rtl.event == VP_RTL_EVENT_LAND_HANDOFF);
    assert(combined.navigation.landing.guidance.phase == VP_LANDING_PHASE_DESCEND);
    assert(combined.navigation.landing.controllers.target_applied);
    assert(combined.safety_cycle.readiness.battery_valid);
    assert(combined.safety_cycle.failsafe_input.battery_state ==
           VP_FAILSAFE_BATTERY_VALID);
    assert(combined.safety_cycle.failsafe_input.communication_age_valid);
    assert(combined.safety_cycle.failsafe_input.communication_age_us == 50U);
    assert(combined.safety_cycle.failsafe_input.gnss_valid);
    assert(combined.safety_cycle.readiness.imu_healthy);
    assert(combined.safety_cycle.readiness.estimator_valid);
    assert(combined.safety_cycle.readiness.attitude_valid);
    assert(combined.safety_cycle.readiness.navigation_valid);
    assert(combined.safety_cycle.readiness.altitude_valid);
    assert(combined.safety_cycle.readiness.vertical_state_valid);
    assert(combined.safety_cycle.failsafe_input.altitude_valid);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    landing_input.altitude_m = 0.1f;
    landing_input.position_ned_m.z = -0.1f;
    landing_input.vertical_velocity_m_s = -0.1f;
    landing_input.touchdown_detected = true;
    landing_input.now_us = 200U;
    assert(vp_safety_cycle_run_with_rtl_landing_all_health_and_estimator_and_actions(
               &receiver, &battery_snapshot, &link_status, &imu_snapshot,
               &barometer_snapshot, &gnss_snapshot,
               &estimator_config, &estimator_output, 20U,
               &ready, &input,
               &navigation, &rtl, &landing, &position, &altitude, &rtl_input,
               &landing_input, 0.0f, &runtime, &failsafe, &mission, &output,
               10.0f, &combined) ==
           VP_RESULT_OK);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    landing_input.now_us = 300U;
    fake.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_safety_cycle_run_with_rtl_landing_all_health_and_estimator_and_actions(
               &receiver, &battery_snapshot, &link_status, &imu_snapshot,
               &barometer_snapshot, &gnss_snapshot,
               &estimator_config, &estimator_output, 20U,
               &ready, &input,
               &navigation, &rtl, &landing, &position, &altitude, &rtl_input,
               &landing_input, 0.0f, &runtime, &failsafe, &mission, &output,
               10.0f, &combined) ==
           VP_RESULT_IO_ERROR);
    assert(combined.navigation_status == VP_RESULT_OK);
    assert(combined.safety_cycle_status == VP_RESULT_IO_ERROR);
    assert(combined.navigation.landing.guidance.event ==
           VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(combined.safety_cycle.action_event.actuator_disarm_required);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    landing_input.navigation_valid = false;
    landing_input.now_us = 400U;
    fake.safe_result = VP_RESULT_OK;
    assert(vp_safety_cycle_run_with_rtl_landing_all_health_and_estimator_and_actions(
               &receiver, &battery_snapshot, &link_status, &imu_snapshot,
               &barometer_snapshot, &gnss_snapshot,
               &estimator_config, &estimator_output, 20U,
               &ready, &input,
               &navigation, &rtl, &landing, &position, &altitude, &rtl_input,
               &landing_input, 0.0f, &runtime, &failsafe, &mission, &output,
               10.0f, &combined) ==
           VP_RESULT_OK);
    assert(combined.navigation.landing.guidance.event ==
           VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(combined.safety_cycle.action_event.actuator_disarm_required);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

static void test_composed_cycle_aborts_mission_and_routes_mode(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_mission_config_t mission_config = {5U, 10000U};
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_mission_t mission;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    initialize_auto_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    mission.state = VP_MISSION_STATE_ACTIVE;
    mission.committed_count = 5U;
    mission.current_sequence = 2U;
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    input.mission_abort_requested = true;
    input.navigation_valid = true;
    input.position_valid = true;
    input.home_valid = true;
    input.rtl_guidance_ready = true;

    assert(vp_safety_cycle_run_with_actions(
               &receiver, &ready, &input, &runtime, &failsafe, &mission,
               &output, 10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.decision.action ==
           VP_FAILSAFE_ACTION_ABORT_MISSION_AND_REQUEST_MODE);
    assert(cycle.action_event.mission_abort_required);
    assert(cycle.action_event.mode_transition_applied);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_RTL);
    assert(cycle.mission_abort_applied);
    assert(cycle.mission_abort_status == VP_RESULT_OK);
    assert(cycle.mission_abort_result.event == VP_MISSION_EVENT_MISSION_ABORTED);
    assert(mission.state == VP_MISSION_STATE_ABORTED);
    assert(fake.safe_calls == 1U);
}

static void test_actuator_fault_invalidates_readiness(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_mission_config_t mission_config = {5U, 10000U};
    const vp_altitude_mode_runtime_config_t mode_config = runtime_config();
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_mission_t mission;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);
    vp_actuator_command_t command = {0};
    uint32_t arm_failures = 0U;

    assert(vp_altitude_mode_runtime_initialize(&mode_config, &runtime) ==
           VP_RESULT_OK);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    command.enabled = true;
    fake.write_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_IO_ERROR);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
    fake.write_result = VP_RESULT_OK;

    assert(vp_safety_cycle_run_with_actions(
               &receiver, &ready, &input, &runtime, &failsafe, &mission,
               &output, 10.0f, &cycle) == VP_RESULT_OK);
    assert(!cycle.readiness.actuator_healthy);
    assert(!cycle.failsafe_input.actuator_healthy);
    assert(!cycle.failsafe_input.flight.armable);
    assert(cycle.decision.action == VP_FAILSAFE_ACTION_INHIBIT_ARM);
    assert(cycle.action_event.arm_inhibit_required);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);

    assert(vp_actuator_output_recover(&output, &runtime) == VP_RESULT_OK);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);
    assert(vp_safety_cycle_run_with_actions(
               &receiver, &ready, &input, &runtime, &failsafe, &mission,
               &output, 10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.readiness.actuator_healthy);
    assert(cycle.failsafe_input.actuator_healthy);
    assert(cycle.failsafe_input.flight.armable);
    assert(vp_altitude_mode_runtime_arm(&runtime, &cycle.readiness, 10.0f,
                                        &arm_failures) == VP_RESULT_OK);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
}

static void test_armed_actuator_fault_retries_safe_output(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_mission_config_t mission_config = {5U, 10000U};
    vp_flight_readiness_t ready = readiness();
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_mission_t mission;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);
    vp_actuator_command_t command = {0};

    initialize_alt_hold_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    command.enabled = true;
    fake.write_result = VP_RESULT_IO_ERROR;
    assert(vp_actuator_output_apply(&output, VP_VEHICLE_ARMED, &command) ==
           VP_RESULT_IO_ERROR);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
    assert(fake.safe_calls == 1U);

    fake.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_safety_cycle_run_with_actions(
               &receiver, &ready, &input, &runtime, &failsafe, &mission,
               &output, 10.0f, &cycle) == VP_RESULT_IO_ERROR);
    assert(cycle.decision.action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE);
    assert(cycle.action_event.block_mode_commands);
    assert(fake.safe_calls == 2U);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    fake.safe_result = VP_RESULT_OK;
    assert(vp_safety_cycle_run_with_actions(
               &receiver, &ready, &input, &runtime, &failsafe, &mission,
               &output, 10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.decision.action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE);
    assert(fake.safe_calls == 3U);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

static void test_battery_snapshot_drives_failsafe_cycle(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    const vp_mission_config_t mission_config = {5U, 10000U};
    const vp_altitude_mode_runtime_config_t mode_config = runtime_config();
    vp_battery_health_config_t battery_config = {0};
    vp_battery_sample_t sample = {0};
    vp_battery_health_t battery_health;
    vp_battery_health_snapshot_t battery_snapshot;
    vp_flight_readiness_t ready = readiness();
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_mission_t mission;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    battery_config.required_fields = VP_BATTERY_HAS_VOLTAGE;
    battery_config.maximum_age_us = 100U;
    battery_config.failures_before_fault = 2U;
    battery_config.minimum_voltage_v = 8.0f;
    battery_config.maximum_voltage_v = 13.0f;
    battery_config.critical_voltage_v = 9.6f;
    battery_config.critical_recovery_voltage_v = 10.0f;
    battery_config.warning_voltage_v = 10.5f;
    battery_config.warning_recovery_voltage_v = 10.8f;
    assert(vp_battery_health_initialize(&battery_config, &battery_health) ==
           VP_RESULT_OK);
    sample.sample_time_us = 1000U;
    sample.timestamp_valid = true;
    sample.valid_fields = VP_BATTERY_HAS_VOLTAGE;
    sample.voltage_v = 9.5f;
    assert(vp_battery_health_observe(&battery_health, VP_RESULT_OK, &sample,
                                     1000U) == VP_RESULT_OK);
    assert(vp_battery_health_get_snapshot(&battery_health, 1000U,
                                          &battery_snapshot) == VP_RESULT_OK);

    initialize_alt_hold_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_mission_initialize(&mission, &mission_config) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    assert(vp_safety_cycle_run_with_battery_and_actions(
               &receiver, &battery_snapshot, &ready, &input, &runtime,
               &failsafe, &mission, &output, 10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.readiness.battery_valid);
    assert(cycle.failsafe_input.battery_state == VP_FAILSAFE_BATTERY_CRITICAL);
    assert(cycle.decision.selected_reason == VP_FAILSAFE_REASON_BATTERY_CRITICAL);
    assert(cycle.decision.critical_latched);
    assert(cycle.action_event.mode_transition_applied);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_LAND);

    assert(vp_battery_health_get_snapshot(&battery_health, 1200U,
                                          &battery_snapshot) == VP_RESULT_OK);
    assert(vp_altitude_mode_runtime_initialize(&mode_config, &runtime) ==
           VP_RESULT_OK);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_safety_cycle_run_with_battery_and_actions(
               &receiver, &battery_snapshot, &ready, &input, &runtime,
               &failsafe, &mission, &output, 10.0f, &cycle) == VP_RESULT_OK);
    assert(!cycle.readiness.battery_valid);
    assert(cycle.failsafe_input.battery_state == VP_FAILSAFE_BATTERY_UNKNOWN);
    assert(cycle.decision.action == VP_FAILSAFE_ACTION_INHIBIT_ARM);
    assert(cycle.decision.critical_latched);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
}

static void test_integrated_landed_disarm_waits_for_safe_output(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    initialize_landed_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    input.landing_confirmation_valid = true;
    input.landing_confirmed = true;

    assert(vp_safety_cycle_run_with_actuator(
               &receiver, &ready, &input, &runtime, &failsafe, &output,
               10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.decision.action == VP_FAILSAFE_ACTION_DISARM_LANDED);
    assert(cycle.action_event.actuator_disarm_required);
    assert(fake.safe_calls == 2U);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);
}

static void test_landing_confirmation_binding_gates_landed_disarm(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_landing_guidance_output_t landing = {0};
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    initialize_landed_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);

    /* A stale caller confirmation is cleared when guidance has no event. */
    input.landing_confirmation_valid = true;
    input.landing_confirmed = true;
    assert(vp_landing_confirmation_bind_failsafe(&landing, &input) ==
           VP_RESULT_OK);
    assert(!input.landing_confirmation_valid && !input.landing_confirmed);
    assert(vp_safety_cycle_run_with_actuator(
               &receiver, &ready, &input, &runtime, &failsafe, &output,
               10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.decision.action != VP_FAILSAFE_ACTION_DISARM_LANDED);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    landing.event = VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED;
    landing.phase = VP_LANDING_PHASE_COMPLETE;
    assert(vp_landing_confirmation_bind_failsafe(&landing, &input) ==
           VP_RESULT_OK);
    assert(input.landing_confirmation_valid && input.landing_confirmed);
    assert(vp_safety_cycle_run_with_actuator(
               &receiver, &ready, &input, &runtime, &failsafe, &output,
               10.0f, &cycle) == VP_RESULT_OK);
    assert(cycle.decision.action == VP_FAILSAFE_ACTION_DISARM_LANDED);
    assert(fake.safe_calls == 2U);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(output.state == VP_ACTUATOR_OUTPUT_SAFE);
}

static void test_integrated_disarm_failure_keeps_runtime_armed(void)
{
    const vp_failsafe_config_t failsafe_config = {100U, 1000U, 10000U, false};
    vp_receiver_health_snapshot_t receiver = healthy_receiver();
    vp_flight_readiness_t ready = readiness();
    vp_failsafe_input_t input = failsafe_input();
    vp_altitude_mode_runtime_t runtime;
    vp_failsafe_t failsafe;
    vp_safety_cycle_output_t cycle = {0};
    vp_actuator_output_t output = VP_ACTUATOR_OUTPUT_INITIALIZER;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t interface = fake_actuator_interface(&fake);

    initialize_landed_runtime(&runtime, &ready);
    assert(vp_failsafe_initialize(&failsafe_config, &failsafe) == VP_RESULT_OK);
    assert(vp_actuator_output_initialize(&interface, &output) == VP_RESULT_OK);
    fake.safe_result = VP_RESULT_IO_ERROR;
    input.landing_confirmation_valid = true;
    input.landing_confirmed = true;

    assert(vp_safety_cycle_run_with_actuator(
               &receiver, &ready, &input, &runtime, &failsafe, &output,
               10.0f, &cycle) == VP_RESULT_IO_ERROR);
    assert(cycle.action_event.actuator_disarm_required);
    assert(fake.safe_calls == 2U);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
    assert(output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

int main(void)
{
    test_receiver_loss_requests_land_and_exits_alt_hold();
    test_denied_transition_preserves_runtime_and_decision();
    test_composed_cycle_aborts_mission_and_routes_mode();
    test_actuator_fault_invalidates_readiness();
    test_armed_actuator_fault_retries_safe_output();
    test_battery_snapshot_drives_failsafe_cycle();
    test_integrated_landed_disarm_waits_for_safe_output();
    test_landing_confirmation_binding_gates_landed_disarm();
    test_landing_composed_safety_cycle_retries_safe_disarm();
    test_integrated_disarm_failure_keeps_runtime_armed();
    test_control_safety_runtime_applies_failsafe_before_control();
    test_control_fault_is_rechecked_and_blocks_in_same_tick();
    test_control_safety_runtime_recovers_only_when_disarmed();
    return 0;
}
