#include <assert.h>

#include "mission_progress_runtime_binding.h"

static void initialize_runtime_inputs(
    vp_mission_t *mission,
    vp_navigation_t *navigation,
    vp_position_controller_t *position_controller,
    vp_velocity_controller_t *velocity_controller,
    vp_mission_progress_outbox_t *outbox,
    vp_mission_guidance_input_t *input)
{
    const vp_mission_config_t mission_config = {5U, 1000000U};
    const vp_mission_start_eligibility_t eligibility = {
        true, true, true, true, true, true, true};
    const vp_mission_waypoint_t waypoint = {
        {0.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        1.0f, 1.0f, 0.5f, 5000000U};
    const vp_navigation_config_t navigation_config = {1000.0};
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
    assert(vp_mission_upload_begin(mission, 1U, 1U, 1U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(mission, 1U, 0U, &waypoint, 2U) == VP_RESULT_OK);
    assert(vp_mission_upload_commit(mission, 1U, 3U) == VP_RESULT_OK);
    assert(vp_mission_start(mission, &eligibility, 4U) == VP_RESULT_OK);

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
                                              position_controller) == VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(position_controller, true) ==
           VP_RESULT_OK);
    assert(vp_velocity_controller_initialize(&velocity_config,
                                              velocity_controller) == VP_RESULT_OK);
    assert(vp_velocity_controller_set_enabled(velocity_controller, true) ==
           VP_RESULT_OK);
    assert(vp_mission_progress_outbox_initialize(outbox, 0U) == VP_RESULT_OK);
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

static void test_waypoint_completion_and_progress_commit_together(void)
{
    vp_mission_t mission;
    vp_navigation_t navigation;
    vp_position_controller_t position_controller;
    vp_velocity_controller_t velocity_controller;
    vp_mission_progress_outbox_t outbox;
    vp_mission_guidance_input_t input;
    vp_mission_control_output_t output;
    vp_mission_progress_runtime_binding_t binding;

    initialize_runtime_inputs(&mission, &navigation, &position_controller,
                              &velocity_controller, &outbox, &input);
    assert(vp_mission_progress_runtime_binding_step(
               &binding, &mission, &navigation, &position_controller,
               &velocity_controller, &outbox, &input, &output) == VP_RESULT_OK);
    assert(mission.state == VP_MISSION_STATE_COMPLETE);
    assert(output.guidance.mission.event == VP_MISSION_EVENT_MISSION_COMPLETE);
    assert(!output.acceleration_setpoint_valid);
    assert(outbox.count == 1U);
    assert(outbox.events[outbox.read_index].completed_count == 1U);
}

static void test_outbox_error_rolls_back_mission_and_controllers(void)
{
    vp_mission_t mission;
    vp_navigation_t navigation;
    vp_position_controller_t position_controller;
    vp_velocity_controller_t velocity_controller;
    vp_mission_progress_outbox_t outbox;
    vp_mission_guidance_input_t input;
    vp_mission_control_output_t output;
    vp_mission_progress_runtime_binding_t binding;
    float prior_integrator;

    initialize_runtime_inputs(&mission, &navigation, &position_controller,
                              &velocity_controller, &outbox, &input);
    prior_integrator = position_controller.axis[0].integrator;
    outbox.write_index = VP_MISSION_MAX_WAYPOINTS;
    assert(vp_mission_progress_runtime_binding_step(
               &binding, &mission, &navigation, &position_controller,
               &velocity_controller, &outbox, &input, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(mission.state == VP_MISSION_STATE_ACTIVE);
    assert(mission.current_sequence == 0U);
    assert(position_controller.axis[0].integrator == prior_integrator);
    assert(outbox.write_index == VP_MISSION_MAX_WAYPOINTS);
}

int main(void)
{
    test_waypoint_completion_and_progress_commit_together();
    test_outbox_error_rolls_back_mission_and_controllers();
    return 0;
}
