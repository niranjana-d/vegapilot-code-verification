#include <assert.h>

#include "position_hold_binding.h"

static vp_position_hold_binding_t make_binding(void)
{
    vp_position_hold_binding_config_t config = {0};
    const vp_pid_config_t pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f};
    vp_position_hold_binding_t binding;
    uint32_t axis;
    config.minimum_dt_s = 0.001f;
    config.maximum_dt_s = 0.5f;
    config.position_controller.maximum_velocity_m_s = 2.0f;
    config.position_controller.maximum_acceleration_m_s2 = 1.0f;
    config.velocity_controller.maximum_velocity_m_s = 2.0f;
    config.velocity_controller.maximum_acceleration_m_s2 = 1.0f;
    for (axis = 0U; axis < 3U; ++axis) {
        config.position_controller.axis[axis] = pid;
        config.velocity_controller.axis[axis] = pid;
    }
    assert(vp_position_hold_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    return binding;
}

static vp_position_hold_binding_input_t make_input(
    vp_flight_mode_status_t *mode)
{
    vp_position_hold_binding_input_t input = {0};
    mode->safety_state = VP_VEHICLE_ARMED;
    mode->flight_mode = VP_FLIGHT_MODE_POS_HOLD;
    mode->mode_ready = true;
    input.mode = mode;
    input.position_ned_m = (vp_vec3f_t){1.0f, 2.0f, -3.0f};
    input.velocity_ned_m_s = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    input.navigation_valid = true;
    input.position_valid = true;
    input.velocity_valid = true;
    input.dt_s = 0.01f;
    return input;
}

static void test_capture_and_closed_position_velocity_loop(void)
{
    vp_position_hold_binding_t binding = make_binding();
    vp_position_hold_binding_output_t output;
    vp_flight_mode_status_t mode = {0};
    vp_position_hold_binding_input_t input = make_input(&mode);

    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_setpoint_valid);
    assert(output.hold_position_ned_m.x == 1.0f);
    assert(output.hold_position_ned_m.y == 2.0f);
    assert(output.hold_position_ned_m.z == -3.0f);
    assert(output.velocity.acceleration_setpoint_ned_m_s2.x == 0.0f);

    input.position_ned_m.x = 2.0f;
    input.velocity_ned_m_s.x = 0.5f;
    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.hold_position_ned_m.x == 1.0f);
    assert(output.position.velocity_setpoint_ned_m_s.x < 0.0f);
    assert(output.velocity.acceleration_setpoint_ned_m_s2.x < 0.0f);
}

static void test_disarm_resets_and_rearming_recaptures_position(void)
{
    vp_position_hold_binding_t binding = make_binding();
    vp_position_hold_binding_output_t output;
    vp_flight_mode_status_t mode = {0};
    vp_position_hold_binding_input_t input = make_input(&mode);

    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    mode.safety_state = VP_VEHICLE_DISARMED;
    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(!binding.target_valid);
    assert(output.acceleration_setpoint_valid == false);

    mode.safety_state = VP_VEHICLE_ARMED;
    input.position_ned_m.x = 4.0f;
    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.hold_position_ned_m.x == 4.0f);
}

static void test_mode_exit_and_invalid_input_do_not_emit_targets(void)
{
    vp_position_hold_binding_t binding = make_binding();
    vp_position_hold_binding_output_t output;
    vp_flight_mode_status_t mode = {0};
    vp_position_hold_binding_input_t input = make_input(&mode);

    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    input.navigation_valid = false;
    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(!output.acceleration_setpoint_valid);
    input.navigation_valid = true;
    mode.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    assert(vp_position_hold_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(!binding.target_valid);
    assert(!output.acceleration_setpoint_valid);
}

int main(void)
{
    test_capture_and_closed_position_velocity_loop();
    test_disarm_resets_and_rearming_recaptures_position();
    test_mode_exit_and_invalid_input_do_not_emit_targets();
    return 0;
}
