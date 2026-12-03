#include <assert.h>

#include "mission_control_binding.h"

static void initialize_inputs(vp_mission_t *mission,
                              vp_navigation_t *navigation,
                              vp_position_controller_t *position_controller,
                              vp_velocity_controller_t *velocity_controller,
                              vp_mission_guidance_input_t *input)
{
    const vp_mission_config_t mission_config = {5U, 1000000U};
    const vp_mission_start_eligibility_t start = {
        true, true, true, true, true, true, true};
    const vp_mission_waypoint_t waypoint = {
        {0.0001, 0.0, 10.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        1.0f, 1.0f, 0.5f, 5000000U};
    const vp_navigation_config_t navigation_config = {100.0};
    const vp_geodetic_position_t home = {
        0.0, 0.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_navigation_home_eligibility_t home_eligibility = {
        true, true, true, true};
    const vp_pid_config_t pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f};
    vp_position_controller_config_t position_config;
    vp_velocity_controller_config_t velocity_config;
    uint32_t axis;

    assert(vp_mission_initialize(mission, &mission_config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(mission, 7U, 1U, 1U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(mission, 7U, 0U, &waypoint, 2U) ==
           VP_RESULT_OK);
    assert(vp_mission_upload_commit(mission, 7U, 3U) == VP_RESULT_OK);
    assert(vp_mission_start(mission, &start, 4U) == VP_RESULT_OK);

    assert(vp_navigation_init(navigation, &navigation_config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &home_eligibility) ==
           VP_RESULT_OK);

    position_config.maximum_velocity_m_s = 2.0f;
    position_config.maximum_acceleration_m_s2 = 1.0f;
    velocity_config.maximum_velocity_m_s = 2.0f;
    velocity_config.maximum_acceleration_m_s2 = 1.0f;
    for (axis = 0U; axis < 3U; ++axis) {
        position_config.axis[axis] = pid;
        velocity_config.axis[axis] = pid;
    }
    assert(vp_position_controller_initialize(&position_config,
                                              position_controller) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(position_controller, true) ==
           VP_RESULT_OK);
    assert(vp_velocity_controller_initialize(&velocity_config,
                                              velocity_controller) ==
           VP_RESULT_OK);
    assert(vp_velocity_controller_set_enabled(velocity_controller, true) ==
           VP_RESULT_OK);

    *input = (vp_mission_guidance_input_t){
        .auto_mission_mode_active = true,
        .navigation_valid = true,
        .required_conditions_met = true,
        .position_ned_m = {0.0f, 0.0f, 0.0f},
        .velocity_ned_m_s = {0.0f, 0.0f, 0.0f},
        .velocity_valid = true,
        .dt_s = 0.1f,
        .now_us = 100U,
    };
}

static void test_mission_setpoint_reaches_acceleration_transactionally(void)
{
    vp_mission_t mission;
    vp_mission_control_binding_t binding;
    vp_navigation_t navigation;
    vp_position_controller_t position_controller;
    vp_velocity_controller_t velocity_controller;
    vp_mission_guidance_input_t input;
    vp_mission_control_output_t output;

    initialize_inputs(&mission, &navigation, &position_controller,
                      &velocity_controller, &input);
    assert(vp_mission_control_binding_step(
               &binding, &mission, &navigation, &position_controller,
               &velocity_controller, &input, &output) == VP_RESULT_OK);
    assert(output.guidance.target_valid);
    assert(output.acceleration_setpoint_valid);
    assert(output.velocity.velocity_setpoint_ned_m_s.x > 0.0f);
    assert(output.velocity.acceleration_setpoint_ned_m_s2.x > 0.0f);

    input.position_ned_m = output.guidance.target_position_ned_m;
    input.now_us += 100U;
    output.acceleration_setpoint_valid = true;
    assert(vp_mission_control_binding_step(
               &binding, &mission, &navigation, &position_controller,
               &velocity_controller, &input, &output) == VP_RESULT_OK);
    assert(output.guidance.mission.event == VP_MISSION_EVENT_MISSION_COMPLETE);
    assert(!output.guidance.target_valid);
    assert(!output.acceleration_setpoint_valid);
    assert(mission.state == VP_MISSION_STATE_COMPLETE);
}

static void test_controller_rejection_rolls_back_mission_and_position_state(void)
{
    vp_mission_t mission;
    vp_mission_control_binding_t binding;
    vp_navigation_t navigation;
    vp_position_controller_t position_controller;
    vp_velocity_controller_t velocity_controller;
    vp_mission_guidance_input_t input;
    vp_mission_control_output_t output;
    vp_vec3f_t previous_velocity_setpoint;
    float previous_integral;

    initialize_inputs(&mission, &navigation, &position_controller,
                      &velocity_controller, &input);
    assert(vp_velocity_controller_set_enabled(&velocity_controller, false) ==
           VP_RESULT_OK);
    previous_velocity_setpoint =
        position_controller.previous_velocity_setpoint_ned_m_s;
    previous_integral = position_controller.axis[0].integrator;

    assert(vp_mission_control_binding_step(
               &binding, &mission, &navigation, &position_controller,
               &velocity_controller, &input, &output) == VP_RESULT_NOT_READY);
    assert(mission.state == VP_MISSION_STATE_ACTIVE);
    assert(mission.current_sequence == 0U);
    assert(position_controller.previous_velocity_setpoint_ned_m_s.x ==
           previous_velocity_setpoint.x);
    assert(position_controller.previous_velocity_setpoint_ned_m_s.y ==
           previous_velocity_setpoint.y);
    assert(position_controller.previous_velocity_setpoint_ned_m_s.z ==
           previous_velocity_setpoint.z);
    assert(position_controller.axis[0].integrator == previous_integral);
    assert(output.guidance.target_valid);
    assert(!output.acceleration_setpoint_valid);
}

int main(void)
{
    test_mission_setpoint_reaches_acceleration_transactionally();
    test_controller_rejection_rolls_back_mission_and_position_state();
    return 0;
}
