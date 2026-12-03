#include <assert.h>
#include <math.h>

#include "../../firmware/system/autonomous_setpoint_binding.h"

static vp_autonomous_setpoint_binding_config_t make_config(void)
{
    vp_autonomous_setpoint_binding_config_t config = {0};
    uint32_t axis;
    config.return_velocity_controller.maximum_velocity_m_s = 5.0f;
    config.return_velocity_controller.maximum_acceleration_m_s2 = 4.0f;
    for (axis = 0U; axis < VP_VELOCITY_AXIS_COUNT; axis++) {
        vp_pid_config_t *pid =
            &config.return_velocity_controller.axis[axis];
        pid->kp = 1.0f;
        pid->ki = 0.0f;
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

static vp_altitude_controller_config_t make_altitude_config(void)
{
    vp_altitude_controller_config_t config = {0};
    vp_pid_config_t *pid[2] = {&config.altitude, &config.vertical_velocity};
    uint32_t i;
    config.maximum_vertical_velocity_m_s = 2.0f;
    config.maximum_vertical_acceleration_m_s2 = 3.0f;
    for (i = 0U; i < 2U; i++) {
        pid[i]->kp = 1.0f;
        pid[i]->anti_windup_gain = 1.0f;
        pid[i]->minimum_dt_s = 0.001f;
        pid[i]->maximum_dt_s = 0.1f;
        pid[i]->output_minimum = -3.0f;
        pid[i]->output_maximum = 3.0f;
        pid[i]->integrator_minimum = -1.0f;
        pid[i]->integrator_maximum = 1.0f;
    }
    return config;
}

static vp_autonomous_setpoint_binding_input_t ready_input(
    vp_flight_mode_status_t *mode)
{
    vp_autonomous_setpoint_binding_input_t input = {0};
    mode->safety_state = VP_VEHICLE_ARMED;
    mode->flight_mode = VP_FLIGHT_MODE_ALT_HOLD;
    mode->mode_ready = true;
    input.mode = mode;
    input.yaw_valid = true;
    input.attitude_valid = true;
    input.rate_valid = true;
    input.estimated_attitude_body_to_ned.w = 1.0f;
    input.dt_s = 0.01f;
    return input;
}

static void test_altitude_hold_maps_up_acceleration_to_ned_down(void)
{
    vp_autonomous_setpoint_binding_t binding;
    vp_autonomous_control_binding_input_t output;
    vp_autonomous_setpoint_binding_input_t input;
    vp_altitude_controller_output_t altitude = {0};
    vp_flight_mode_status_t mode = {0};
    const vp_autonomous_setpoint_binding_config_t config = make_config();
    assert(vp_autonomous_setpoint_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input = ready_input(&mode);
    altitude.vertical_acceleration_setpoint_m_s2 = 1.5f;
    input.altitude = &altitude;
    input.altitude_valid = true;
    input.horizontal_acceleration_ned_m_s2 = (vp_vec3f_t){0.2f, -0.3f, 50.0f};
    input.desired_yaw_rad = 0.4f;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_valid);
    assert(fabsf(output.desired_acceleration_ned_m_s2.x - 0.2f) < 1e-6f);
    assert(fabsf(output.desired_acceleration_ned_m_s2.y + 0.3f) < 1e-6f);
    assert(fabsf(output.desired_acceleration_ned_m_s2.z + 1.5f) < 1e-6f);
    assert(output.desired_yaw_rad == 0.4f);
}

static void test_position_hold_and_mission_acceleration_passthrough(void)
{
    vp_autonomous_setpoint_binding_t binding;
    vp_autonomous_control_binding_input_t output;
    vp_autonomous_setpoint_binding_input_t input;
    vp_position_hold_binding_output_t position_hold = {0};
    vp_mission_control_output_t mission = {0};
    vp_flight_mode_status_t mode = {0};
    const vp_autonomous_setpoint_binding_config_t config = make_config();
    assert(vp_autonomous_setpoint_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input = ready_input(&mode);
    position_hold.acceleration_setpoint_valid = true;
    position_hold.velocity.acceleration_setpoint_ned_m_s2 =
        (vp_vec3f_t){0.5f, -0.25f, 1.0f};
    input.position_hold = &position_hold;
    mode.flight_mode = VP_FLIGHT_MODE_POS_HOLD;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_valid);
    assert(output.desired_acceleration_ned_m_s2.z == 1.0f);

    input.position_hold = NULL;
    mission.acceleration_setpoint_valid = true;
    mission.velocity.acceleration_setpoint_ned_m_s2 =
        (vp_vec3f_t){-1.0f, 0.75f, 0.25f};
    input.mission = &mission;
    mode.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_valid);
    assert(output.desired_acceleration_ned_m_s2.x == -1.0f);
    assert(output.desired_acceleration_ned_m_s2.y == 0.75f);
    assert(output.desired_acceleration_ned_m_s2.z == 0.25f);
}

static void test_rtl_and_landing_use_bounded_velocity_control(void)
{
    vp_autonomous_setpoint_binding_t binding;
    vp_autonomous_control_binding_input_t output;
    vp_autonomous_setpoint_binding_input_t input;
    vp_rtl_landing_runtime_output_t rtl_landing = {0};
    vp_landing_runtime_output_t landing = {0};
    vp_flight_mode_status_t mode = {0};
    const vp_autonomous_setpoint_binding_config_t config = make_config();
    assert(vp_autonomous_setpoint_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input = ready_input(&mode);
    input.rtl_landing = &rtl_landing;
    input.velocity_valid = true;
    rtl_landing.rtl_status = VP_RESULT_OK;
    rtl_landing.rtl.target_valid = true;
    rtl_landing.rtl.position.velocity_setpoint_ned_m_s =
        (vp_vec3f_t){2.0f, -1.0f, 0.5f};
    input.measured_velocity_ned_m_s = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    mode.flight_mode = VP_FLIGHT_MODE_RTL;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_valid);
    assert(fabsf(output.desired_acceleration_ned_m_s2.x - 2.0f) < 1e-6f);
    assert(fabsf(output.desired_acceleration_ned_m_s2.y + 1.0f) < 1e-6f);
    assert(vp_autonomous_setpoint_binding_apply_tracking_feedback(
               &binding, &input, (vp_vec3f_t){0.0f, 0.0f, 0.0f}) ==
           VP_RESULT_OK);

    input.rtl_landing = NULL;
    input.landing = &landing;
    input.landing_status = VP_RESULT_OK;
    landing.controllers.target_applied = true;
    landing.controllers.position.velocity_setpoint_ned_m_s =
        (vp_vec3f_t){1.0f, 0.5f, 0.0f};
    landing.controllers.altitude.vertical_velocity_setpoint_m_s = 0.25f;
    landing.controllers.altitude.vertical_acceleration_setpoint_m_s2 = 0.75f;
    mode.flight_mode = VP_FLIGHT_MODE_LAND;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_valid);
    assert(fabsf(output.desired_acceleration_ned_m_s2.x - 1.0f) < 1e-6f);
    assert(fabsf(output.desired_acceleration_ned_m_s2.y - 0.5f) < 1e-6f);
    assert(fabsf(output.desired_acceleration_ned_m_s2.z + 0.75f) < 1e-6f);

    rtl_landing.landing_active = true;
    rtl_landing.landing_status = VP_RESULT_OK;
    rtl_landing.landing = landing;
    input.landing = NULL;
    input.rtl_landing = &rtl_landing;
    mode.flight_mode = VP_FLIGHT_MODE_RTL;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.acceleration_valid);
    assert(fabsf(output.desired_acceleration_ned_m_s2.z + 0.75f) < 1e-6f);
}

static void test_tracking_feedback_routes_to_mode_controllers(void)
{
    vp_autonomous_setpoint_binding_t binding;
    vp_autonomous_setpoint_binding_input_t input;
    vp_autonomous_setpoint_binding_config_t config = make_config();
    vp_altitude_mode_runtime_t altitude_runtime = {0};
    vp_altitude_controller_t landing_altitude_controller;
    vp_altitude_controller_config_t altitude_config = make_altitude_config();
    vp_altitude_controller_output_t altitude_output = {0};
    vp_position_hold_binding_t position_state = {0};
    vp_position_hold_binding_output_t position_output = {0};
    vp_rtl_landing_runtime_output_t rtl_landing = {0};
    vp_landing_runtime_output_t landing = {0};
    vp_flight_mode_status_t mode = {0};
    vp_velocity_controller_t position_velocity;
    const vp_vec3f_t achieved = {0.25f, -0.5f, -0.75f};

    assert(vp_autonomous_setpoint_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_initialize(
               &altitude_config, &altitude_runtime.altitude_hold.controller) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(
               &altitude_runtime.altitude_hold.controller, true) ==
           VP_RESULT_OK);
    altitude_runtime.altitude_hold.reference_valid = true;
    altitude_runtime.modes.safety_state = VP_VEHICLE_ARMED;
    altitude_runtime.modes.flight_mode = VP_FLIGHT_MODE_ALT_HOLD;
    input = ready_input(&mode);
    mode.flight_mode = VP_FLIGHT_MODE_ALT_HOLD;
    input.altitude = &altitude_output;
    input.altitude_valid = true;
    input.altitude_runtime = &altitude_runtime;
    assert(vp_autonomous_setpoint_binding_apply_tracking_feedback(
               &binding, &input, achieved) == VP_RESULT_OK);

    assert(vp_velocity_controller_initialize(
               &config.return_velocity_controller,
               &position_velocity) == VP_RESULT_OK);
    assert(vp_velocity_controller_set_enabled(&position_velocity, true) ==
           VP_RESULT_OK);
    position_state.velocity_candidate = position_velocity;
    position_output.acceleration_setpoint_valid = true;
    input.position_hold = &position_output;
    input.position_hold_state = &position_state;
    input.altitude = NULL;
    input.altitude_runtime = NULL;
    mode.flight_mode = VP_FLIGHT_MODE_POS_HOLD;
    assert(vp_autonomous_setpoint_binding_apply_tracking_feedback(
               &binding, &input, achieved) == VP_RESULT_OK);

    assert(vp_altitude_controller_initialize(
               &altitude_config, &landing_altitude_controller) == VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(
               &landing_altitude_controller, true) == VP_RESULT_OK);
    landing.controllers.target_applied = true;
    landing.controllers.altitude.vertical_velocity_setpoint_m_s = 0.5f;
    input.position_hold = NULL;
    input.position_hold_state = NULL;
    input.landing = &landing;
    input.landing_altitude_controller = &landing_altitude_controller;
    input.landing_status = VP_RESULT_OK;
    mode.flight_mode = VP_FLIGHT_MODE_LAND;
    assert(vp_autonomous_setpoint_binding_apply_tracking_feedback(
               &binding, &input, achieved) == VP_RESULT_OK);

    rtl_landing.landing_active = true;
    rtl_landing.landing_status = VP_RESULT_OK;
    rtl_landing.landing = landing;
    input.landing = NULL;
    input.rtl_landing = &rtl_landing;
    mode.flight_mode = VP_FLIGHT_MODE_RTL;
    assert(vp_autonomous_setpoint_binding_apply_tracking_feedback(
               &binding, &input, achieved) == VP_RESULT_OK);
}

static void test_rejected_source_and_disarmed_mode_do_not_emit_acceleration(void)
{
    vp_autonomous_setpoint_binding_t binding;
    vp_autonomous_control_binding_input_t output;
    vp_autonomous_setpoint_binding_input_t input;
    vp_flight_mode_status_t mode = {0};
    const vp_autonomous_setpoint_binding_config_t config = make_config();
    assert(vp_autonomous_setpoint_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input = ready_input(&mode);
    mode.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    output.acceleration_valid = true;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(!output.acceleration_valid);
    binding.return_velocity_controller.axis[VP_VELOCITY_AXIS_NORTH].integrator =
        0.4f;
    mode.mode_ready = false;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_NOT_READY);
    assert(binding.return_velocity_controller.axis[VP_VELOCITY_AXIS_NORTH]
               .integrator == 0.0f);
    mode.mode_ready = true;
    binding.return_velocity_controller.axis[VP_VELOCITY_AXIS_NORTH].integrator =
        0.5f;

    mode.safety_state = VP_VEHICLE_DISARMED;
    assert(vp_autonomous_setpoint_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.mode == &mode);
    assert(!output.acceleration_valid);
    assert(binding.return_velocity_controller.axis[VP_VELOCITY_AXIS_NORTH]
               .integrator == 0.0f);
}

int main(void)
{
    test_altitude_hold_maps_up_acceleration_to_ned_down();
    test_position_hold_and_mission_acceleration_passthrough();
    test_rtl_and_landing_use_bounded_velocity_control();
    test_tracking_feedback_routes_to_mode_controllers();
    test_rejected_source_and_disarmed_mode_do_not_emit_acceleration();
    return 0;
}
