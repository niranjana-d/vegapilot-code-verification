#include <assert.h>
#include <string.h>

#include "mavlink_flight_command_binding.h"

typedef struct {
    uint32_t safe_calls;
    vp_result_t safe_result;
    bool disarm_authorized;
} mock_command_actuator_t;

static vp_result_t mock_force_safe(void *context)
{
    mock_command_actuator_t *mock = (mock_command_actuator_t *)context;
    mock->safe_calls++;
    return mock->safe_result;
}

static vp_result_t authorize_disarm(
    void *context,
    const vp_mavlink_command_long_t *command)
{
    const bool authorized = *(const bool *)context;
    (void)command;
    return authorized ? VP_RESULT_OK : VP_RESULT_NOT_READY;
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

static void test_mode_arm_and_safe_disarm_commands(void)
{
    const vp_mavlink_flight_mode_map_entry_t mode_map[] = {
        {10U, VP_FLIGHT_MODE_STABILIZE},
        {20U, VP_FLIGHT_MODE_ALT_HOLD},
    };
    vp_altitude_mode_runtime_t runtime;
    vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_failsafe_action_event_t failsafe_event = {0};
    vp_actuator_output_t actuator = {0};
    mock_command_actuator_t actuator_mock = {0U, VP_RESULT_OK, true};
    vp_mavlink_flight_command_binding_t binding;
    vp_mavlink_command_long_t command = {0};

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) == VP_RESULT_OK);
    actuator.initialized = true;
    actuator.state = VP_ACTUATOR_OUTPUT_SAFE;
    actuator.actuator.context = &actuator_mock;
    actuator.actuator.force_safe = mock_force_safe;
    binding = (vp_mavlink_flight_command_binding_t){
        &runtime, &actuator, &readiness, &failsafe_event, mode_map, 2U,
        10.0f, authorize_disarm, &actuator_mock.disarm_authorized};

    command.command = VP_MAV_CMD_DO_SET_MODE;
    command.parameters[0] = (float)VP_MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    command.parameters[1] = 20.0f;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_ACCEPTED);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);

    failsafe_event.block_mode_commands = true;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_TEMPORARILY_REJECTED);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_ALT_HOLD);
    failsafe_event.block_mode_commands = false;

    command.command = VP_MAV_CMD_COMPONENT_ARM_DISARM;
    command.parameters[0] = 1.0f;
    command.parameters[1] = 0.0f;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_ACCEPTED);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);

    command.parameters[0] = 0.0f;
    actuator_mock.safe_result = VP_RESULT_IO_ERROR;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_FAILED);
    assert(runtime.modes.safety_state == VP_VEHICLE_ARMED);
    assert(actuator_mock.safe_calls == 1U);

    actuator_mock.safe_result = VP_RESULT_OK;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_ACCEPTED);
    assert(runtime.modes.safety_state == VP_VEHICLE_DISARMED);
    assert(actuator_mock.safe_calls == 2U);

    actuator_mock.disarm_authorized = false;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_TEMPORARILY_REJECTED);
    assert(actuator_mock.safe_calls == 2U);

    command.command = 999U;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_UNSUPPORTED);
}

static void test_mode_map_rejects_nonintegral_and_unknown_custom_modes(void)
{
    const vp_mavlink_flight_mode_map_entry_t mode_map[] = {
        {1U, VP_FLIGHT_MODE_STABILIZE},
    };
    vp_altitude_mode_runtime_t runtime;
    vp_altitude_mode_runtime_config_t config = runtime_config();
    vp_flight_readiness_t readiness = ready_snapshot();
    vp_failsafe_action_event_t failsafe_event = {0};
    vp_actuator_output_t actuator = {0};
    mock_command_actuator_t actuator_mock = {0U, VP_RESULT_OK, true};
    vp_mavlink_flight_command_binding_t binding;
    vp_mavlink_command_long_t command = {0};

    assert(vp_altitude_mode_runtime_initialize(&config, &runtime) == VP_RESULT_OK);
    binding = (vp_mavlink_flight_command_binding_t){
        &runtime, &actuator, &readiness, &failsafe_event, mode_map, 1U,
        10.0f, authorize_disarm, &actuator_mock.disarm_authorized};
    command.command = VP_MAV_CMD_DO_SET_MODE;
    command.parameters[0] = 1.0f;
    command.parameters[1] = 1.5f;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_UNSUPPORTED);
    command.parameters[1] = 2.0f;
    assert(vp_mavlink_flight_command_execute(&binding, &command) ==
           VP_MAV_RESULT_UNSUPPORTED);
    assert(runtime.modes.flight_mode == VP_FLIGHT_MODE_STABILIZE);
}

int main(void)
{
    test_mode_arm_and_safe_disarm_commands();
    test_mode_map_rejects_nonintegral_and_unknown_custom_modes();
    return 0;
}
