#include <assert.h>

#include "mission.h"

static void test_transactional_upload_and_execution(void)
{
    vp_mission_t mission;
    const vp_mission_config_t config = {5U, 1000000U};
    const vp_mission_waypoint_t waypoint = {
        {12.0, 77.0, 20.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        2.0f, 1.0f, 0.5f, 5000000U};
    const vp_mission_start_eligibility_t eligible = {
        true, true, true, true, true, true, true};
    vp_mission_waypoint_t readback;
    vp_mission_update_input_t update = {
        true, true, 1.0f, 0.0f, 0.0f, true, true, true, 100U};
    vp_mission_update_result_t result;

    assert(vp_mission_initialize(&mission, &config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(&mission, 42U, 1U, 0U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(&mission, 42U, 1U, &waypoint, 10U) ==
           VP_RESULT_INVALID_ARGUMENT);
    /* A sequence error discards the candidate; begin a clean transaction. */
    assert(vp_mission_upload_begin(&mission, 42U, 1U, 20U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(&mission, 42U, 0U, &waypoint, 30U) ==
           VP_RESULT_OK);
    assert(vp_mission_upload_item(&mission, 42U, 0U, &waypoint, 40U) ==
           VP_RESULT_OK); /* identical immediate retry */
    assert(vp_mission_upload_commit(&mission, 42U, 50U) == VP_RESULT_OK);
    assert(vp_mission_readback(&mission, 0U, &readback) == VP_RESULT_OK);
    assert(readback.position.latitude_deg == waypoint.position.latitude_deg);
    assert(vp_mission_start(&mission, &eligible, 60U) == VP_RESULT_OK);
    update.now_us = 100U;
    update.vertical_distance_to_waypoint_m = 2.0f;
    assert(vp_mission_update(&mission, &update, &result) == VP_RESULT_OK);
    assert(result.event == VP_MISSION_EVENT_NONE);
    update.vertical_distance_to_waypoint_m = 0.0f;
    update.speed_m_s = 0.6f;
    assert(vp_mission_update(&mission, &update, &result) == VP_RESULT_OK);
    assert(result.event == VP_MISSION_EVENT_NONE);
    update.speed_m_s = 0.0f;
    assert(vp_mission_update(&mission, &update, &result) == VP_RESULT_OK);
    assert(result.event == VP_MISSION_EVENT_MISSION_COMPLETE);
    assert(result.completed_count == 1U);
    assert(mission.state == VP_MISSION_STATE_COMPLETE);
}

static void test_invalid_waypoint_and_timeout(void)
{
    vp_mission_t mission;
    const vp_mission_config_t config = {5U, 100U};
    vp_mission_waypoint_t waypoint = {
        {0.0, 0.0, 0.0f, VP_ALTITUDE_REFERENCE_HOME_RELATIVE},
        1.0f, 1.0f, 0.5f, 200U};
    assert(vp_mission_initialize(&mission, &config) == VP_RESULT_OK);
    assert(vp_mission_upload_begin(&mission, 3U, 1U, 0U) == VP_RESULT_OK);
    waypoint.acceptance_radius_m = 0.0f;
    assert(vp_mission_upload_item(&mission, 3U, 0U, &waypoint, 1U) ==
           VP_RESULT_DATA_INVALID);
    assert(mission.state == VP_MISSION_STATE_EMPTY);
    assert(vp_mission_upload_begin(&mission, 4U, 1U, 0U) == VP_RESULT_OK);
    assert(vp_mission_upload_item(&mission, 4U, 0U, &waypoint, 100U) ==
           VP_RESULT_NOT_READY);
    assert(mission.last_error == VP_MISSION_ERROR_TIMEOUT);
}

int main(void)
{
    test_transactional_upload_and_execution();
    test_invalid_waypoint_and_timeout();
    return 0;
}
