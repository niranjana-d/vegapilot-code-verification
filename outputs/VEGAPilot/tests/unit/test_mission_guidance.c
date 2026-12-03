#include <assert.h>

#include "mission_guidance.h"

static void initialize_active_mission(vp_mission_t *mission,
                                      vp_navigation_t *navigation,
                                      vp_position_controller_t *controller,
                                      const uint16_t waypoint_count)
{
    const vp_mission_config_t mission_config = {5U, 1000000U};
    const vp_mission_start_eligibility_t mission_eligibility = {
        true, true, true, true, true, true, true};
    const vp_navigation_config_t navigation_config = {100.0};
    const vp_geodetic_position_t home = {
        0.0, 0.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_navigation_home_eligibility_t home_eligibility = {
        true, true, true, true};
    const vp_position_controller_config_t controller_config = {
        {{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
          -2.0f, 2.0f, -2.0f, 2.0f},
         {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
          -2.0f, 2.0f, -2.0f, 2.0f},
         {1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
          -2.0f, 2.0f, -2.0f, 2.0f}},
        2.0f,
        1.0f,
    };

    assert(vp_mission_initialize(mission, &mission_config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(mission, 7U, waypoint_count, 0U) ==
           VP_RESULT_OK);
    {
        uint16_t sequence;
        for (sequence = 0U; sequence < waypoint_count; sequence++) {
            const vp_mission_waypoint_t waypoint = {
                {0.0001 * (double)(sequence + 1U), 0.0, 10.0f,
                 VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
                1.0f,
                1.0f,
                0.5f,
                5000000U,
            };
            assert(vp_mission_upload_item(mission, 7U, sequence, &waypoint,
                                          (uint64_t)sequence + 1U) ==
                   VP_RESULT_OK);
        }
    }
    assert(vp_mission_upload_commit(mission, 7U,
                                    (uint64_t)waypoint_count + 1U) ==
           VP_RESULT_OK);
    assert(vp_mission_start(mission, &mission_eligibility,
                            (uint64_t)waypoint_count + 2U) == VP_RESULT_OK);
    assert(vp_navigation_init(navigation, &navigation_config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &home_eligibility) ==
           VP_RESULT_OK);
    assert(vp_position_controller_initialize(&controller_config, controller) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(controller, true) == VP_RESULT_OK);
}

static void test_waypoint_guidance_and_completion_boundary(void)
{
    vp_mission_t mission;
    vp_navigation_t navigation;
    vp_position_controller_t controller;
    vp_mission_guidance_output_t output;
    vp_mission_guidance_input_t input = {
        true, true, true, false, false, {0.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 0.0f}, true, 0.1f, 100U};

    initialize_active_mission(&mission, &navigation, &controller, 1U);
    assert(vp_mission_guidance_step(&mission, &navigation, &controller,
                                    &input, &output) == VP_RESULT_OK);
    assert(output.target_valid);
    assert(output.target_position_ned_m.x > 10.0f);
    assert(output.vertical_distance_to_waypoint_m > 9.0f);
    assert(output.speed_m_s == 0.0f);
    assert(output.position.velocity_setpoint_ned_m_s.x > 0.0f);

    input.position_ned_m = output.target_position_ned_m;
    input.now_us = 200U;
    assert(vp_mission_guidance_step(&mission, &navigation, &controller,
                                    &input, &output) == VP_RESULT_OK);
    assert(output.mission.event == VP_MISSION_EVENT_MISSION_COMPLETE);
    assert(!output.target_valid);
    assert(mission.state == VP_MISSION_STATE_COMPLETE);
}

static void test_five_waypoint_guidance_sequence(void)
{
    vp_mission_t mission;
    vp_navigation_t navigation;
    vp_position_controller_t controller;
    vp_mission_guidance_output_t output;
    vp_mission_guidance_input_t input = {
        true, true, true, false, false, {0.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 0.0f}, true, 0.1f, 100U};
    uint16_t sequence;

    initialize_active_mission(&mission, &navigation, &controller, 5U);
    for (sequence = 0U; sequence < 5U; sequence++) {
        assert(mission.current_sequence == sequence);
        assert(vp_mission_guidance_step(&mission, &navigation, &controller,
                                        &input, &output) == VP_RESULT_OK);
        assert(output.target_valid);
        assert(output.mission.event == VP_MISSION_EVENT_NONE);
        input.position_ned_m = output.target_position_ned_m;
        input.now_us += 100U;
        assert(vp_mission_guidance_step(&mission, &navigation, &controller,
                                        &input, &output) == VP_RESULT_OK);
        assert(!output.target_valid);
        if (sequence < 4U) {
            assert(output.mission.event == VP_MISSION_EVENT_WAYPOINT_REACHED);
            assert(output.mission.current_sequence == sequence + 1U);
        } else {
            assert(output.mission.event == VP_MISSION_EVENT_MISSION_COMPLETE);
            assert(mission.state == VP_MISSION_STATE_COMPLETE);
            assert(output.mission.completed_count == 5U);
        }
        input.now_us += 100U;
    }
}

int main(void)
{
    test_waypoint_guidance_and_completion_boundary();
    test_five_waypoint_guidance_sequence();
    return 0;
}
