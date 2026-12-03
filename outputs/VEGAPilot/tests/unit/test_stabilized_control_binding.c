#include <assert.h>
#include <math.h>

#include "stabilized_control_binding.h"

static vp_motor_mixer_t make_mixer(void)
{
    vp_motor_mixer_t mixer;
    vp_motor_mixer_config_t config = {0};
    const vp_vec3f_t contribution[VP_MOTOR_COUNT] = {
        {1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, -1.0f},
        {-1.0f, -1.0f, 1.0f}, {1.0f, -1.0f, -1.0f},
    };
    uint32_t motor;
    config.minimum_demand = 0.05f;
    config.maximum_demand = 0.95f;
    for (motor = 0U; motor < VP_MOTOR_COUNT; ++motor) {
        config.motor[motor].actuator_index = motor;
        config.motor[motor].rotation = (motor % 2U)
            ? VP_MOTOR_ROTATION_CCW : VP_MOTOR_ROTATION_CW;
        config.motor[motor].control_contribution = contribution[motor];
    }
    assert(vp_motor_mixer_initialize(&config, &mixer) == VP_RESULT_OK);
    return mixer;
}

static vp_stabilized_control_binding_config_t make_config(void)
{
    vp_stabilized_control_binding_config_t config = {0};
    const vp_pid_config_t pid = {
        0.2f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.1f,
        -1.0f, 1.0f, -1.0f, 1.0f};
    uint32_t axis;
    config.manual_control_limits.maximum_sample_age_us = 100U;
    config.manual_control_limits.maximum_roll_rad = 0.5f;
    config.manual_control_limits.maximum_pitch_rad = 0.5f;
    config.manual_control_limits.maximum_yaw_rate_rad_s = 1.0f;
    config.manual_control_limits.minimum_throttle = 0.05f;
    config.manual_control_limits.maximum_throttle = 0.95f;
    config.manual_control_limits.stick_deadband = 0.05f;
    config.manual_control_limits.stick_expo = 0.2f;
    config.manual_control_limits.roll_sign = 1.0f;
    config.manual_control_limits.pitch_sign = 1.0f;
    config.manual_control_limits.yaw_sign = 1.0f;
    config.minimum_dt_s = 0.001f;
    config.maximum_dt_s = 0.1f;
    config.attitude_controller.rate_gain_per_rad =
        (vp_vec3f_t){1.0f, 1.0f, 1.0f};
    config.attitude_controller.maximum_rate_body_frd_rad_s =
        (vp_vec3f_t){3.0f, 3.0f, 1.0f};
    config.attitude_controller.minimum_quaternion_norm = 0.01f;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; ++axis) {
        config.rate_controller.axis[axis] = pid;
    }
    return config;
}

static vp_stabilized_control_binding_input_t make_input(
    vp_flight_mode_status_t *mode,
    vp_manual_control_setpoint_t *manual)
{
    vp_stabilized_control_binding_input_t input = {0};
    mode->safety_state = VP_VEHICLE_ARMED;
    mode->flight_mode = VP_FLIGHT_MODE_STABILIZE;
    mode->mode_ready = true;
    mode->manual_inputs_allowed = true;
    manual->roll_rad = 0.0f;
    manual->pitch_rad = 0.0f;
    manual->yaw_rate_rad_s = 0.5f;
    manual->throttle_normalized = 0.5f;
    manual->sample_time_us = 100U;
    manual->valid = true;
    input.mode = mode;
    input.manual_setpoint = manual;
    input.estimated_attitude_body_to_ned = (vp_quatf_t){1, 0, 0, 0};
    input.measured_rate_body_frd_rad_s = (vp_vec3f_t){0, 0, 0};
    input.attitude_valid = true;
    input.rate_valid = true;
    input.dt_s = 0.01f;
    input.now_us = 100U;
    return input;
}

static void test_armed_stabilize_produces_bounded_motor_command(void)
{
    vp_stabilized_control_binding_t binding;
    vp_stabilized_control_binding_output_t output;
    vp_stabilized_control_binding_config_t config = make_config();
    vp_motor_mixer_t mixer = make_mixer();
    vp_flight_mode_status_t mode = {0};
    vp_manual_control_setpoint_t manual = {0};
    vp_stabilized_control_binding_input_t input = make_input(&mode, &manual);
    uint32_t motor;

    assert(vp_stabilized_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    assert(vp_stabilized_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_OK);
    assert(output.motor_command_valid);
    assert(output.mixer.actuator_command.enabled);
    assert(binding.yaw_target_initialized);
    assert(binding.yaw_target_rad > 0.0f);
    assert(output.desired_attitude_body_to_ned.z > 0.0f);
    for (motor = 0U; motor < VP_MOTOR_COUNT; ++motor) {
        assert(output.mixer.actuator_command.motor_demand[motor] >= 0.05f);
        assert(output.mixer.actuator_command.motor_demand[motor] <= 0.95f);
    }
    assert(vp_stabilized_control_binding_reset(&binding) == VP_RESULT_OK);
    assert(!binding.yaw_target_initialized);
    assert(binding.rate_candidate.axis[2].integrator == 0.0f);
}

static void test_stale_manual_input_emits_no_command_or_state_update(void)
{
    vp_stabilized_control_binding_t binding;
    vp_stabilized_control_binding_output_t output;
    vp_stabilized_control_binding_config_t config = make_config();
    vp_motor_mixer_t mixer = make_mixer();
    vp_flight_mode_status_t mode = {0};
    vp_manual_control_setpoint_t manual = {0};
    vp_stabilized_control_binding_input_t input = make_input(&mode, &manual);

    assert(vp_stabilized_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    assert(vp_stabilized_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_OK);
    {
        const float previous_yaw_target = binding.yaw_target_rad;
        input.now_us = 1000U;
        assert(vp_stabilized_control_binding_step(&binding, &mixer, &input,
                                                  &output) ==
               VP_RESULT_NOT_READY);
        assert(!output.motor_command_valid);
        assert(binding.yaw_target_rad == previous_yaw_target);
    }
}

static void test_disarmed_always_emits_safe_disabled_command(void)
{
    vp_stabilized_control_binding_t binding;
    vp_stabilized_control_binding_output_t output;
    vp_stabilized_control_binding_config_t config = make_config();
    vp_motor_mixer_t mixer = make_mixer();
    vp_flight_mode_status_t mode = {0};
    vp_stabilized_control_binding_input_t input = {0};

    assert(vp_stabilized_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    mode.safety_state = VP_VEHICLE_DISARMED;
    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.mode = &mode;
    assert(vp_stabilized_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_OK);
    assert(output.motor_command_valid);
    assert(!output.mixer.actuator_command.enabled);
    assert(output.mixer.actuator_command.motor_demand[0] == 0.0f);
}

static void test_manual_setpoint_outside_mapped_limits_is_rejected(void)
{
    vp_stabilized_control_binding_t binding;
    vp_stabilized_control_binding_output_t output;
    vp_stabilized_control_binding_config_t config = make_config();
    vp_motor_mixer_t mixer = make_mixer();
    vp_flight_mode_status_t mode = {0};
    vp_manual_control_setpoint_t manual = {0};
    vp_stabilized_control_binding_input_t input = make_input(&mode, &manual);

    assert(vp_stabilized_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input.manual_setpoint->roll_rad = 0.6f;
    assert(vp_stabilized_control_binding_step(&binding, &mixer, &input,
                                              &output) ==
           VP_RESULT_DATA_INVALID);
    assert(!output.motor_command_valid);
    assert(!binding.yaw_target_initialized);
}

int main(void)
{
    test_armed_stabilize_produces_bounded_motor_command();
    test_stale_manual_input_emits_no_command_or_state_update();
    test_disarmed_always_emits_safe_disabled_command();
    test_manual_setpoint_outside_mapped_limits_is_rejected();
    return 0;
}
