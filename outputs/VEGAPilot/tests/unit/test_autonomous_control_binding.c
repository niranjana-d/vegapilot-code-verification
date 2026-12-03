#include <assert.h>
#include <math.h>
#include <string.h>

#include "../../firmware/system/autonomous_control_binding.h"

static vp_result_t map_acceleration(void *context,
                                    float requested_acceleration,
                                    float *out_collective)
{
    const float scale = *(const float *)context;
    *out_collective = requested_acceleration * scale;
    return VP_RESULT_OK;
}

static vp_result_t acceleration_from_collective(void *context,
                                                float collective,
                                                float *out_acceleration)
{
    const float scale = *(const float *)context;
    *out_acceleration = collective / scale;
    return VP_RESULT_OK;
}

static vp_pid_config_t pid_config(void)
{
    vp_pid_config_t config = {0};
    config.kp = 1.0f;
    config.ki = 0.1f;
    config.derivative_time_constant_s = 0.02f;
    config.anti_windup_gain = 1.0f;
    config.minimum_dt_s = 0.001f;
    config.maximum_dt_s = 0.1f;
    config.output_minimum = -1.0f;
    config.output_maximum = 1.0f;
    config.integrator_minimum = -0.5f;
    config.integrator_maximum = 0.5f;
    return config;
}

static void make_mixer(vp_motor_mixer_t *mixer)
{
    vp_motor_mixer_config_t config = {0};
    uint32_t motor;
    config.minimum_demand = 0.05f;
    config.maximum_demand = 0.95f;
    config.motor[0].control_contribution = (vp_vec3f_t){1.0f, 1.0f, 1.0f};
    config.motor[1].control_contribution = (vp_vec3f_t){-1.0f, -1.0f, 1.0f};
    config.motor[2].control_contribution = (vp_vec3f_t){-1.0f, 1.0f, -1.0f};
    config.motor[3].control_contribution = (vp_vec3f_t){1.0f, -1.0f, -1.0f};
    for (motor = 0U; motor < VP_MOTOR_COUNT; motor++) {
        config.motor[motor].actuator_index = motor;
        config.motor[motor].rotation = (motor & 1U) == 0U
            ? VP_MOTOR_ROTATION_CW
            : VP_MOTOR_ROTATION_CCW;
    }
    assert(vp_motor_mixer_initialize(&config, mixer) == VP_RESULT_OK);
}

static vp_autonomous_control_binding_config_t make_binding_config(
    float *thrust_scale)
{
    vp_autonomous_control_binding_config_t config = {0};
    uint32_t axis;
    config.minimum_dt_s = 0.001f;
    config.maximum_dt_s = 0.05f;
    config.acceleration_to_attitude.gravity_m_s2 = 9.81f;
    config.acceleration_to_attitude.maximum_tilt_rad = 0.6f;
    config.acceleration_to_attitude.minimum_vertical_thrust_acceleration_m_s2 =
        0.5f;
    config.acceleration_to_attitude.minimum_quaternion_norm = 0.001f;
    config.acceleration_to_attitude.map_thrust_acceleration = map_acceleration;
    config.acceleration_to_attitude.get_thrust_acceleration_for_collective =
        acceleration_from_collective;
    config.acceleration_to_attitude.thrust_map_context = thrust_scale;
    config.attitude_controller.rate_gain_per_rad = (vp_vec3f_t){2.0f, 2.0f,
                                                                1.0f};
    config.attitude_controller.maximum_rate_body_frd_rad_s =
        (vp_vec3f_t){3.0f, 3.0f, 2.0f};
    config.attitude_controller.minimum_quaternion_norm = 0.001f;
    for (axis = 0U; axis < VP_RATE_AXIS_COUNT; axis++) {
        config.rate_controller.axis[axis] = pid_config();
    }
    return config;
}

static vp_autonomous_control_binding_input_t ready_input(void)
{
    static const vp_flight_mode_status_t ready_mode = {
        .safety_state = VP_VEHICLE_ARMED,
        .flight_mode = VP_FLIGHT_MODE_AUTO_MISSION,
        .mode_ready = true,
    };
    vp_autonomous_control_binding_input_t input = {0};
    input.mode = &ready_mode;
    input.estimated_attitude_body_to_ned.w = 1.0f;
    input.acceleration_valid = true;
    input.attitude_valid = true;
    input.rate_valid = true;
    input.dt_s = 0.01f;
    return input;
}

static void test_autonomous_setpoint_reaches_mixer_and_tracks_achieved_thrust(void)
{
    float thrust_scale = 0.05f;
    const vp_autonomous_control_binding_config_t config =
        make_binding_config(&thrust_scale);
    vp_autonomous_control_binding_t binding;
    vp_autonomous_control_binding_input_t input = ready_input();
    vp_autonomous_control_binding_output_t output;
    vp_motor_mixer_t mixer;
    make_mixer(&mixer);
    assert(vp_autonomous_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);

    input.desired_acceleration_ned_m_s2.x = 4.0f;
    input.desired_yaw_rad = 0.2f;
    assert(vp_autonomous_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_OK);
    assert(output.motor_command_valid);
    assert(output.mixer.actuator_command.enabled);
    assert(output.acceleration_to_attitude.collective_thrust_normalized ==
           output.mixer.achieved_collective_thrust);
    assert(isfinite(output.acceleration_to_attitude
                        .achieved_acceleration_ned_m_s2.x));
}

static void test_disarmed_and_not_ready_paths_do_not_request_motor_output(void)
{
    float thrust_scale = 0.05f;
    const vp_autonomous_control_binding_config_t config =
        make_binding_config(&thrust_scale);
    vp_autonomous_control_binding_t binding;
    vp_autonomous_control_binding_input_t input = ready_input();
    vp_autonomous_control_binding_output_t output;
    vp_motor_mixer_t mixer;
    vp_flight_mode_status_t mode = *input.mode;
    make_mixer(&mixer);
    assert(vp_autonomous_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);

    mode.safety_state = VP_VEHICLE_DISARMED;
    input.mode = &mode;
    assert(vp_autonomous_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_OK);
    assert(output.motor_command_valid);
    assert(!output.mixer.actuator_command.enabled);

    mode.safety_state = VP_VEHICLE_ARMED;
    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    input.mode = &mode;
    assert(vp_autonomous_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_NOT_READY);
    assert(!output.motor_command_valid);
}

static void test_rejected_timing_does_not_advance_controllers(void)
{
    float thrust_scale = 0.05f;
    const vp_autonomous_control_binding_config_t config =
        make_binding_config(&thrust_scale);
    vp_autonomous_control_binding_t binding;
    vp_autonomous_control_binding_input_t input = ready_input();
    vp_autonomous_control_binding_output_t output;
    vp_motor_mixer_t mixer;
    const float prior_integrator = 0.0f;
    make_mixer(&mixer);
    assert(vp_autonomous_control_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input.dt_s = 0.0f;
    assert(vp_autonomous_control_binding_step(&binding, &mixer, &input,
                                              &output) == VP_RESULT_DATA_INVALID);
    assert(binding.rate_controller.axis[VP_RATE_AXIS_ROLL].integrator ==
           prior_integrator);
    assert(!output.motor_command_valid);
}

int main(void)
{
    test_autonomous_setpoint_reaches_mixer_and_tracks_achieved_thrust();
    test_disarmed_and_not_ready_paths_do_not_request_motor_output();
    test_rejected_timing_does_not_advance_controllers();
    return 0;
}
