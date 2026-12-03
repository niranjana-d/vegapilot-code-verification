#include <assert.h>

#include "rtl_guidance.h"
#include "rtl_landing_runtime_binding.h"

static void initialize_navigation(vp_navigation_t *navigation)
{
    const vp_navigation_config_t config = {1000.0};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_navigation_home_eligibility_t eligibility = {
        true, true, true, true};
    assert(vp_navigation_init(navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &eligibility) ==
           VP_RESULT_OK);
}

static void initialize_controller(vp_position_controller_t *controller)
{
    const vp_pid_config_t axis = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    const vp_position_controller_config_t config = {
        {axis, axis, axis}, 2.0f, 1.0f};
    assert(vp_position_controller_initialize(&config, controller) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(controller, true) == VP_RESULT_OK);
}

static void test_rtl_climb_return_and_land_handoff(void)
{
    vp_navigation_t navigation;
    vp_rtl_guidance_t rtl;
    vp_position_controller_t controller;
    vp_rtl_guidance_output_t output;
    const vp_rtl_guidance_config_t config = {10.0f, 2.0f, 0.5f, 1000000U};
    vp_rtl_guidance_input_t input = {
        true, true, {5.0f, 0.0f, 2.0f}, 0.1f, 100U};

    initialize_navigation(&navigation);
    initialize_controller(&controller);
    assert(vp_rtl_guidance_initialize(&config, &rtl) == VP_RESULT_OK);
    assert(vp_rtl_guidance_start(&rtl, &navigation, input.position_ned_m,
                                 10U) == VP_RESULT_OK);
    assert(rtl.phase == VP_RTL_PHASE_CLIMB);

    assert(vp_rtl_guidance_step(&rtl, &controller, &input, &output) ==
           VP_RESULT_OK);
    assert(output.target_valid);
    assert(output.target_position_ned_m.x == 5.0f);
    assert(output.target_position_ned_m.z == -10.0f);

    input.position_ned_m.z = -9.7f;
    input.now_us = 200U;
    assert(vp_rtl_guidance_step(&rtl, &controller, &input, &output) ==
           VP_RESULT_OK);
    assert(output.phase == VP_RTL_PHASE_RETURN);
    assert(output.target_valid);
    assert(output.target_position_ned_m.x == 0.0f);

    input.position_ned_m = (vp_vec3f_t){5.0f, 0.0f, -10.0f};
    input.now_us = 300U;
    assert(vp_rtl_guidance_step(&rtl, &controller, &input, &output) ==
           VP_RESULT_OK);
    assert(output.target_position_ned_m.x == 0.0f);
    assert(output.target_position_ned_m.y == 0.0f);

    input.position_ned_m = (vp_vec3f_t){0.5f, 0.0f, -10.0f};
    input.now_us = 400U;
    assert(vp_rtl_guidance_step(&rtl, &controller, &input, &output) ==
           VP_RESULT_OK);
    assert(output.event == VP_RTL_EVENT_LAND_HANDOFF);
    assert(!output.target_valid);
    assert(rtl.phase == VP_RTL_PHASE_COMPLETE);
}

static void test_rtl_handoff_starts_landing_runtime(void)
{
    const vp_rtl_guidance_config_t rtl_config = {5.0f, 1.0f, 0.5f, 1000000U};
    const vp_landing_guidance_config_t landing_config = {
        1.0f, 2.0f, 0.5f, 0.2f, 0.3f, 0.1f, 100U, 20000000U};
    const vp_pid_config_t altitude_pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    const vp_altitude_controller_config_t altitude_config = {
        altitude_pid, altitude_pid, 1.0f, 1.0f};
    vp_navigation_t navigation;
    vp_rtl_guidance_t rtl;
    vp_landing_guidance_t landing;
    vp_position_controller_t position;
    vp_altitude_controller_t altitude;
    vp_rtl_guidance_input_t rtl_input = {
        true, true, {0.0f, 0.0f, -5.0f}, 0.05f, 100U};
    vp_landing_guidance_input_t landing_input = {
        true, true, true, false, {0.0f, 0.0f, -5.0f}, 5.0f, 0.0f,
        0.05f, 100U};
    vp_failsafe_input_t failsafe_input = {0};
    vp_rtl_landing_runtime_output_t output = {0};

    initialize_navigation(&navigation);
    initialize_controller(&position);
    assert(vp_altitude_controller_initialize(&altitude_config, &altitude) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(&altitude, true) == VP_RESULT_OK);
    assert(vp_rtl_guidance_initialize(&rtl_config, &rtl) == VP_RESULT_OK);
    assert(vp_landing_guidance_initialize(&landing_config, &landing) ==
           VP_RESULT_OK);
    assert(vp_rtl_guidance_start(&rtl, &navigation, rtl_input.position_ned_m,
                                 10U) == VP_RESULT_OK);
    failsafe_input.rtl_guidance_ready = true;
    failsafe_input.land_guidance_ready = true;

    assert(vp_rtl_landing_runtime_step(
               &navigation, &rtl, &landing, &position, &altitude,
               &rtl_input, &landing_input, 0.0f, &failsafe_input, &output) ==
           VP_RESULT_OK);
    assert(output.rtl.event == VP_RTL_EVENT_LAND_HANDOFF);
    assert(output.rtl.phase == VP_RTL_PHASE_COMPLETE);
    assert(output.landing_active);
    assert(output.landing.guidance.phase == VP_LANDING_PHASE_DESCEND);
    assert(output.landing.controllers.target_applied);

    landing_input.altitude_m = 0.1f;
    landing_input.position_ned_m.z = -0.1f;
    landing_input.vertical_velocity_m_s = -0.1f;
    landing_input.touchdown_detected = true;
    landing_input.now_us = 200U;
    rtl_input.now_us = 200U;
    assert(vp_rtl_landing_runtime_step(
               &navigation, &rtl, &landing, &position, &altitude,
               &rtl_input, &landing_input, 0.0f, &failsafe_input, &output) ==
           VP_RESULT_OK);
    landing_input.now_us = 300U;
    rtl_input.now_us = 300U;
    assert(vp_rtl_landing_runtime_step(
               &navigation, &rtl, &landing, &position, &altitude,
               &rtl_input, &landing_input, 0.0f, &failsafe_input, &output) ==
           VP_RESULT_OK);
    assert(output.landing.guidance.event ==
           VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(failsafe_input.landing_confirmation_valid);
}

int main(void)
{
    test_rtl_climb_return_and_land_handoff();
    test_rtl_handoff_starts_landing_runtime();
    return 0;
}
