#include <assert.h>
#include <string.h>

#include "../../firmware/system/flight_control_cycle_binding.h"
#include "../../firmware/system/flight_control_dispatch_binding.h"
#include "../../firmware/system/flight_control_runtime_binding.h"

typedef struct {
    uint32_t writes;
    uint32_t safe_calls;
    vp_result_t write_result;
    vp_actuator_command_t last_command;
} fake_actuator_t;

static vp_result_t fake_actuator_initialize(void *context)
{
    (void)context;
    return VP_RESULT_OK;
}

static vp_result_t fake_actuator_write(void *context,
                                      const vp_actuator_command_t *command)
{
    fake_actuator_t *fake = context;
    fake->writes++;
    fake->last_command = *command;
    return fake->write_result;
}

static vp_result_t fake_actuator_force_safe(void *context)
{
    fake_actuator_t *fake = context;
    fake->safe_calls++;
    return VP_RESULT_OK;
}

static vp_result_t map_acceleration(void *context, float acceleration,
                                    float *out_collective)
{
    *out_collective = acceleration * *(const float *)context;
    return VP_RESULT_OK;
}

static vp_result_t acceleration_from_collective(void *context,
                                                float collective,
                                                float *out_acceleration)
{
    *out_acceleration = collective / *(const float *)context;
    return VP_RESULT_OK;
}

static vp_pid_config_t make_pid_config(void)
{
    vp_pid_config_t config = {0};
    config.kp = 0.2f;
    config.ki = 0.1f;
    config.anti_windup_gain = 1.0f;
    config.minimum_dt_s = 0.001f;
    config.maximum_dt_s = 0.1f;
    config.output_minimum = -1.0f;
    config.output_maximum = 1.0f;
    config.integrator_minimum = -0.5f;
    config.integrator_maximum = 0.5f;
    return config;
}

static vp_flight_control_dispatch_config_t make_config(float *thrust_scale)
{
    vp_flight_control_dispatch_config_t config = {0};
    uint32_t axis;
    config.stabilize.manual_control_limits.maximum_sample_age_us = 100U;
    config.stabilize.manual_control_limits.maximum_roll_rad = 0.5f;
    config.stabilize.manual_control_limits.maximum_pitch_rad = 0.5f;
    config.stabilize.manual_control_limits.maximum_yaw_rate_rad_s = 1.0f;
    config.stabilize.manual_control_limits.minimum_throttle = 0.05f;
    config.stabilize.manual_control_limits.maximum_throttle = 0.95f;
    config.stabilize.manual_control_limits.roll_sign = 1.0f;
    config.stabilize.manual_control_limits.pitch_sign = 1.0f;
    config.stabilize.manual_control_limits.yaw_sign = 1.0f;
    config.stabilize.minimum_dt_s = 0.001f;
    config.stabilize.maximum_dt_s = 0.05f;
    config.stabilize.attitude_controller.rate_gain_per_rad =
        (vp_vec3f_t){1.0f, 1.0f, 1.0f};
    config.stabilize.attitude_controller.maximum_rate_body_frd_rad_s =
        (vp_vec3f_t){3.0f, 3.0f, 2.0f};
    config.stabilize.attitude_controller.minimum_quaternion_norm = 0.001f;

    config.autonomous.minimum_dt_s = 0.001f;
    config.autonomous.maximum_dt_s = 0.05f;
    config.autonomous.acceleration_to_attitude.gravity_m_s2 = 9.81f;
    config.autonomous.acceleration_to_attitude.maximum_tilt_rad = 0.6f;
    config.autonomous.acceleration_to_attitude
        .minimum_vertical_thrust_acceleration_m_s2 = 0.5f;
    config.autonomous.acceleration_to_attitude.minimum_quaternion_norm =
        0.001f;
    config.autonomous.acceleration_to_attitude.map_thrust_acceleration =
        map_acceleration;
    config.autonomous.acceleration_to_attitude
        .get_thrust_acceleration_for_collective =
        acceleration_from_collective;
    config.autonomous.acceleration_to_attitude.thrust_map_context = thrust_scale;
    config.autonomous.attitude_controller.rate_gain_per_rad =
        (vp_vec3f_t){2.0f, 2.0f, 1.0f};
    config.autonomous.attitude_controller.maximum_rate_body_frd_rad_s =
        (vp_vec3f_t){3.0f, 3.0f, 2.0f};
    config.autonomous.attitude_controller.minimum_quaternion_norm = 0.001f;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        config.stabilize.rate_controller.axis[axis] = make_pid_config();
        config.autonomous.rate_controller.axis[axis] = make_pid_config();
    }
    return config;
}

static vp_autonomous_setpoint_binding_config_t make_setpoint_config(void)
{
    vp_autonomous_setpoint_binding_config_t config = {0};
    uint32_t axis;
    config.return_velocity_controller.maximum_velocity_m_s = 5.0f;
    config.return_velocity_controller.maximum_acceleration_m_s2 = 4.0f;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        vp_pid_config_t *pid =
            &config.return_velocity_controller.axis[axis];
        pid->kp = 1.0f;
        pid->minimum_dt_s = 0.001f;
        pid->maximum_dt_s = 0.1f;
        pid->output_minimum = -4.0f;
        pid->output_maximum = 4.0f;
        pid->integrator_minimum = -1.0f;
        pid->integrator_maximum = 1.0f;
    }
    return config;
}

static void make_mixer(vp_motor_mixer_t *mixer)
{
    vp_motor_mixer_config_t config = {0};
    const vp_vec3f_t contribution[VP_MOTOR_COUNT] = {
        {1.0f, 1.0f, 1.0f}, {-1.0f, -1.0f, 1.0f},
        {-1.0f, 1.0f, -1.0f}, {1.0f, -1.0f, -1.0f}};
    uint32_t motor;
    config.minimum_demand = 0.05f;
    config.maximum_demand = 0.95f;
    for (motor = 0U; motor < VP_MOTOR_COUNT; motor++) {
        config.motor[motor].actuator_index = motor;
        config.motor[motor].rotation = (motor & 1U) == 0U
            ? VP_MOTOR_ROTATION_CW : VP_MOTOR_ROTATION_CCW;
        config.motor[motor].control_contribution = contribution[motor];
    }
    assert(vp_motor_mixer_initialize(&config, mixer) == VP_RESULT_OK);
}

static void test_dispatches_stabilized_and_autonomous_modes(void)
{
    float thrust_scale = 0.05f;
    const vp_flight_control_dispatch_config_t config =
        make_config(&thrust_scale);
    vp_flight_control_dispatch_binding_t binding;
    vp_flight_control_dispatch_input_t input = {0};
    vp_flight_control_dispatch_output_t output;
    vp_stabilized_control_binding_input_t stabilize = {0};
    vp_autonomous_control_binding_input_t autonomous = {0};
    vp_flight_mode_status_t mode = {0};
    vp_flight_mode_status_t nested_mode = {0};
    vp_manual_control_setpoint_t manual = {0};
    vp_motor_mixer_t mixer;

    make_mixer(&mixer);
    assert(vp_flight_control_dispatch_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    mode.safety_state = VP_VEHICLE_ARMED;
    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    mode.mode_ready = true;
    mode.manual_inputs_allowed = true;
    manual.throttle_normalized = 0.5f;
    manual.sample_time_us = 100U;
    manual.valid = true;
    stabilize.manual_setpoint = &manual;
    stabilize.estimated_attitude_body_to_ned.w = 1.0f;
    stabilize.attitude_valid = true;
    stabilize.rate_valid = true;
    stabilize.dt_s = 0.01f;
    stabilize.now_us = 100U;
    input.mode = &mode;
    input.stabilize = &stabilize;
    input.autonomous = &autonomous;

    assert(vp_flight_control_dispatch_binding_step(&binding, &mixer, &input,
                                                   &output) == VP_RESULT_OK);
    assert(output.kind == VP_FLIGHT_CONTROL_DISPATCH_STABILIZE);
    assert(output.motor_command_valid);
    assert(output.control.stabilize.mixer.actuator_command.enabled);

    mode.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    mode.mode_ready = true;
    nested_mode.safety_state = VP_VEHICLE_ARMED;
    nested_mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    autonomous.mode = &nested_mode; /* Stale mode must not control routing. */
    autonomous.acceleration_valid = true;
    autonomous.attitude_valid = true;
    autonomous.rate_valid = true;
    autonomous.estimated_attitude_body_to_ned.w = 1.0f;
    autonomous.desired_acceleration_ned_m_s2.x = 2.0f;
    autonomous.dt_s = 0.01f;
    assert(vp_flight_control_dispatch_binding_step(&binding, &mixer, &input,
                                                   &output) == VP_RESULT_OK);
    assert(output.kind == VP_FLIGHT_CONTROL_DISPATCH_AUTONOMOUS);
    assert(output.motor_command_valid);
    assert(output.control.autonomous.mixer.actuator_command.enabled);
    assert(binding.mode_valid && binding.last_mode == VP_FLIGHT_MODE_AUTO_MISSION);
}

static void test_mode_change_resets_state_and_missing_input_is_safe(void)
{
    float thrust_scale = 0.05f;
    const vp_flight_control_dispatch_config_t config =
        make_config(&thrust_scale);
    vp_flight_control_dispatch_binding_t binding;
    vp_flight_control_dispatch_input_t input = {0};
    vp_flight_control_dispatch_output_t output;
    vp_flight_mode_status_t mode = {0};
    vp_motor_mixer_t mixer;
    make_mixer(&mixer);
    assert(vp_flight_control_dispatch_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);

    binding.mode_valid = true;
    binding.last_mode = VP_FLIGHT_MODE_STABILIZE;
    binding.stabilize.yaw_target_initialized = true;
    binding.stabilize.yaw_target_rad = 1.0f;
    binding.stabilize.rate_candidate.axis[VP_RATE_AXIS_ROLL].integrator = 0.2f;
    mode.safety_state = VP_VEHICLE_ARMED;
    mode.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    input.mode = &mode;
    /* The selected autonomous input is absent: no command may be exposed. */
    assert(vp_flight_control_dispatch_binding_step(&binding, &mixer, &input,
                                                   &output) == VP_RESULT_NOT_READY);
    assert(output.kind == VP_FLIGHT_CONTROL_DISPATCH_NONE);
    assert(!output.motor_command_valid);
    assert(binding.mode_valid && binding.last_mode == VP_FLIGHT_MODE_AUTO_MISSION);
    assert(!binding.stabilize.yaw_target_initialized);
    assert(binding.stabilize.rate_candidate.axis[VP_RATE_AXIS_ROLL].integrator ==
           0.0f);
}

static void test_invalid_mode_clears_output(void)
{
    float thrust_scale = 0.05f;
    const vp_flight_control_dispatch_config_t config =
        make_config(&thrust_scale);
    vp_flight_control_dispatch_binding_t binding;
    vp_flight_control_dispatch_input_t input = {0};
    vp_flight_control_dispatch_output_t output;
    vp_flight_mode_status_t mode = {0};
    vp_motor_mixer_t mixer;
    make_mixer(&mixer);
    assert(vp_flight_control_dispatch_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    memset(&output, 0xA5, sizeof(output));
    mode.flight_mode = VP_FLIGHT_MODE_COUNT;
    input.mode = &mode;
    assert(vp_flight_control_dispatch_binding_step(&binding, &mixer, &input,
                                                   &output) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(output.kind == VP_FLIGHT_CONTROL_DISPATCH_NONE);
    assert(!output.motor_command_valid);
}

static void test_disarmed_mode_emits_safe_output_without_setpoint_input(void)
{
    float thrust_scale = 0.05f;
    const vp_flight_control_dispatch_config_t config =
        make_config(&thrust_scale);
    vp_flight_control_dispatch_binding_t binding;
    vp_flight_control_dispatch_input_t input = {0};
    vp_flight_control_dispatch_output_t output;
    vp_flight_mode_status_t mode = {0};
    vp_motor_mixer_t mixer;
    make_mixer(&mixer);
    assert(vp_flight_control_dispatch_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    mode.safety_state = VP_VEHICLE_DISARMED;
    mode.flight_mode = VP_FLIGHT_MODE_POS_HOLD;
    input.mode = &mode;
    assert(vp_flight_control_dispatch_binding_step(&binding, &mixer, &input,
                                                   &output) == VP_RESULT_OK);
    assert(output.kind == VP_FLIGHT_CONTROL_DISPATCH_AUTONOMOUS);
    assert(output.motor_command_valid);
    assert(!output.control.autonomous.mixer.actuator_command.enabled);
    assert(output.control.autonomous.mixer.actuator_command.motor_demand[0] ==
           0.0f);

    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    assert(vp_flight_control_dispatch_binding_step(&binding, &mixer, &input,
                                                   &output) == VP_RESULT_OK);
    assert(output.kind == VP_FLIGHT_CONTROL_DISPATCH_STABILIZE);
    assert(output.motor_command_valid);
    assert(!output.control.stabilize.mixer.actuator_command.enabled);
    assert(output.control.stabilize.mixer.actuator_command.motor_demand[0] ==
           0.0f);
}

static void test_control_cycle_writes_only_valid_commands_and_fails_safe(void)
{
    float thrust_scale = 0.05f;
    const vp_flight_control_dispatch_config_t config =
        make_config(&thrust_scale);
    vp_flight_control_dispatch_binding_t binding;
    vp_flight_control_dispatch_input_t input = {0};
    vp_flight_control_cycle_output_t output;
    vp_failsafe_input_t failsafe_input = {0};
    vp_stabilized_control_binding_input_t stabilize = {0};
    vp_flight_mode_status_t mode = {0};
    vp_manual_control_setpoint_t manual = {0};
    vp_motor_mixer_t mixer;
    fake_actuator_t fake = {0};
    vp_actuator_interface_t actuator = {0};
    vp_actuator_output_t actuator_output = VP_ACTUATOR_OUTPUT_INITIALIZER;

    make_mixer(&mixer);
    assert(vp_flight_control_dispatch_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    actuator.context = &fake;
    actuator.initialize = fake_actuator_initialize;
    actuator.write = fake_actuator_write;
    actuator.force_safe = fake_actuator_force_safe;
    assert(vp_actuator_output_initialize(&actuator, &actuator_output) ==
           VP_RESULT_OK);

    mode.safety_state = VP_VEHICLE_ARMED;
    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    mode.mode_ready = true;
    mode.manual_inputs_allowed = true;
    manual.throttle_normalized = 0.5f;
    manual.sample_time_us = 100U;
    manual.valid = true;
    stabilize.manual_setpoint = &manual;
    stabilize.estimated_attitude_body_to_ned.w = 1.0f;
    stabilize.attitude_valid = true;
    stabilize.rate_valid = true;
    stabilize.dt_s = 0.01f;
    stabilize.now_us = 100U;
    input.mode = &mode;
    input.stabilize = &stabilize;

    assert(vp_flight_control_cycle_binding_step(
               &binding, &mixer, &actuator_output, &failsafe_input,
               &input, &output) ==
           VP_RESULT_OK);
    assert(output.control_result == VP_RESULT_OK);
    assert(output.actuator_result == VP_RESULT_OK);
    assert(fake.writes == 1U && fake.last_command.enabled);

    stabilize.now_us = 1000U;
    assert(vp_flight_control_cycle_binding_step(
               &binding, &mixer, &actuator_output, &failsafe_input,
               &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.control_result == VP_RESULT_NOT_READY);
    assert(output.actuator_result == VP_RESULT_OK);
    assert(fake.writes == 1U && fake.safe_calls == 2U);
    assert(actuator_output.state == VP_ACTUATOR_OUTPUT_SAFE);
    assert(failsafe_input.critical_control_failure);
    assert(!failsafe_input.controllers_healthy);

    failsafe_input = (vp_failsafe_input_t){0};
    mode.safety_state = VP_VEHICLE_DISARMED;
    mode.flight_mode = VP_FLIGHT_MODE_POS_HOLD;
    input.stabilize = NULL;
    assert(vp_flight_control_cycle_binding_step(
               &binding, &mixer, &actuator_output, &failsafe_input,
               &input, &output) ==
           VP_RESULT_OK);
    assert(output.control.motor_command_valid);
    assert(fake.writes == 1U && fake.safe_calls == 3U);
    assert(!failsafe_input.critical_control_failure);

    mode.safety_state = VP_VEHICLE_ARMED;
    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.stabilize = &stabilize;
    stabilize.now_us = 100U;
    fake.write_result = VP_RESULT_IO_ERROR;
    assert(vp_flight_control_cycle_binding_step(
               &binding, &mixer, &actuator_output, &failsafe_input,
               &input, &output) == VP_RESULT_IO_ERROR);
    assert(output.control_result == VP_RESULT_OK);
    assert(output.actuator_result == VP_RESULT_IO_ERROR);
    assert(failsafe_input.critical_control_failure);
    assert(!failsafe_input.actuator_healthy);
    assert(actuator_output.state == VP_ACTUATOR_OUTPUT_FAULT);
}

static void test_runtime_binding_composes_and_fails_safe(void)
{
    float thrust_scale = 0.05f;
    vp_flight_control_runtime_binding_config_t config = {0};
    vp_flight_control_runtime_binding_t binding;
    vp_flight_control_runtime_input_t input = {0};
    vp_flight_control_runtime_output_t output;
    vp_autonomous_setpoint_binding_input_t setpoints = {0};
    vp_velocity_controller_t mission_velocity_controller;
    vp_flight_mode_status_t mode = {0};
    vp_flight_mode_status_t stale_nested_mode = {0};
    vp_mission_control_output_t mission = {0};
    vp_motor_mixer_t mixer;
    vp_failsafe_input_t failsafe_input = {0};
    fake_actuator_t fake = {0};
    vp_actuator_interface_t actuator = {0};
    vp_actuator_output_t actuator_output = VP_ACTUATOR_OUTPUT_INITIALIZER;

    config.autonomous_setpoint = make_setpoint_config();
    config.control_dispatch = make_config(&thrust_scale);
    assert(vp_velocity_controller_initialize(
               &config.autonomous_setpoint.return_velocity_controller,
               &mission_velocity_controller) == VP_RESULT_OK);
    assert(vp_velocity_controller_set_enabled(
               &mission_velocity_controller, true) == VP_RESULT_OK);
    make_mixer(&mixer);
    assert(vp_flight_control_runtime_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    actuator.context = &fake;
    actuator.initialize = fake_actuator_initialize;
    actuator.write = fake_actuator_write;
    actuator.force_safe = fake_actuator_force_safe;
    assert(vp_actuator_output_initialize(&actuator, &actuator_output) ==
           VP_RESULT_OK);

    mode.safety_state = VP_VEHICLE_ARMED;
    mode.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    mode.mode_ready = true;
    stale_nested_mode.safety_state = VP_VEHICLE_ARMED;
    stale_nested_mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    stale_nested_mode.mode_ready = true;
    mission.acceleration_setpoint_valid = true;
    mission.velocity.acceleration_setpoint_ned_m_s2 =
        (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    setpoints.mode = &stale_nested_mode;
    setpoints.mission = &mission;
    setpoints.mission_velocity_controller = &mission_velocity_controller;
    setpoints.yaw_valid = true;
    setpoints.attitude_valid = true;
    setpoints.rate_valid = true;
    setpoints.estimated_attitude_body_to_ned.w = 1.0f;
    setpoints.dt_s = 0.01f;
    input.mode = &mode;
    input.autonomous_setpoint = &setpoints;
    input.mixer = &mixer;
    input.actuator_output = &actuator_output;
    input.failsafe_input = &failsafe_input;

    assert(vp_flight_control_runtime_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.autonomous_setpoint_attempted);
    assert(output.autonomous_setpoint_result == VP_RESULT_OK);
    assert(output.tracking_feedback_preflight_attempted);
    assert(output.tracking_feedback_preflight_result == VP_RESULT_OK);
    assert(output.cycle.control_result == VP_RESULT_OK);
    assert(output.cycle.actuator_result == VP_RESULT_OK);
    assert(output.tracking_feedback_attempted);
    assert(output.tracking_feedback_result == VP_RESULT_OK);
    assert(output.cycle.control.kind == VP_FLIGHT_CONTROL_DISPATCH_AUTONOMOUS);
    assert(fake.writes == 1U && fake.last_command.enabled);

    setpoints.mission_velocity_controller = NULL;
    assert(vp_flight_control_runtime_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.tracking_feedback_preflight_attempted);
    assert(output.tracking_feedback_preflight_result == VP_RESULT_NOT_READY);
    assert(!output.tracking_feedback_attempted);
    assert(failsafe_input.critical_control_failure);
    assert(!failsafe_input.controllers_healthy);
    assert(fake.writes == 1U && fake.safe_calls == 2U);
    setpoints.mission_velocity_controller = &mission_velocity_controller;
    assert(vp_velocity_controller_set_enabled(
               &mission_velocity_controller, false) == VP_RESULT_OK);
    assert(vp_flight_control_runtime_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.tracking_feedback_preflight_attempted);
    assert(output.tracking_feedback_preflight_result == VP_RESULT_NOT_READY);
    assert(!output.tracking_feedback_attempted);
    assert(fake.writes == 1U && fake.safe_calls == 3U);
    assert(vp_velocity_controller_set_enabled(
               &mission_velocity_controller, true) == VP_RESULT_OK);

    mission.acceleration_setpoint_valid = false;
    assert(vp_flight_control_runtime_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(output.autonomous_setpoint_attempted);
    assert(output.autonomous_setpoint_result == VP_RESULT_NOT_READY);
    assert(output.cycle.actuator_result == VP_RESULT_OK);
    assert(fake.writes == 1U && fake.safe_calls == 4U);
    assert(failsafe_input.critical_control_failure);
}

int main(void)
{
    test_dispatches_stabilized_and_autonomous_modes();
    test_mode_change_resets_state_and_missing_input_is_safe();
    test_invalid_mode_clears_output();
    test_disarmed_mode_emits_safe_output_without_setpoint_input();
    test_control_cycle_writes_only_valid_commands_and_fails_safe();
    test_runtime_binding_composes_and_fails_safe();
    return 0;
}
