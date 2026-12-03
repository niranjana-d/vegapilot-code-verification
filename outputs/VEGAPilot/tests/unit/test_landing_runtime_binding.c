#include <assert.h>

#include "landing_runtime_binding.h"

static void initialize_navigation(vp_navigation_t *navigation)
{
    const vp_navigation_config_t config = {100.0};
    const vp_geodetic_position_t home = {
        12.0, 77.0, 100.0f, VP_ALTITUDE_REFERENCE_MSL};
    const vp_navigation_home_eligibility_t eligibility = {
        true, true, true, true};
    assert(vp_navigation_init(navigation, &config) == VP_RESULT_OK);
    assert(vp_navigation_capture_home(navigation, &home, &eligibility) ==
           VP_RESULT_OK);
}

static void initialize_controllers(vp_position_controller_t *position,
                                   vp_altitude_controller_t *altitude)
{
    const vp_pid_config_t position_pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    const vp_position_controller_config_t position_config = {
        {position_pid, position_pid, position_pid}, 1.0f, 0.5f};
    const vp_pid_config_t altitude_pid = {
        1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, 0.5f,
        -2.0f, 2.0f, -2.0f, 2.0f,
    };
    const vp_altitude_controller_config_t altitude_config = {
        altitude_pid, altitude_pid, 1.0f, 1.0f};
    assert(vp_position_controller_initialize(&position_config, position) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(position, true) == VP_RESULT_OK);
    assert(vp_altitude_controller_initialize(&altitude_config, altitude) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(altitude, true) == VP_RESULT_OK);
}

static void test_landing_runtime_composes_targets_and_persistent_confirmation(
    void)
{
    const vp_landing_guidance_config_t config = {
        1.0f, 2.0f, 1.0f, 0.2f, 0.3f, 0.1f, 100U, 20000000U};
    vp_navigation_t navigation;
    vp_landing_guidance_t guidance;
    vp_position_controller_t position;
    vp_altitude_controller_t altitude;
    vp_landing_guidance_input_t input = {
        true, true, true, false, {0.5f, 0.0f, -5.0f}, 5.0f, 0.0f,
        0.1f, 100U};
    vp_failsafe_input_t failsafe_input = {0};
    vp_landing_runtime_output_t output = {0};

    initialize_navigation(&navigation);
    initialize_controllers(&position, &altitude);
    assert(vp_landing_guidance_initialize(&config, &guidance) == VP_RESULT_OK);
    assert(vp_landing_guidance_start(&guidance, &navigation,
                                     input.position_ned_m, input.altitude_m,
                                     0.0f, 10U) == VP_RESULT_OK);

    assert(vp_landing_runtime_step(&guidance, &position, &altitude, &input,
                                   &failsafe_input, &output) == VP_RESULT_OK);
    assert(output.guidance.phase == VP_LANDING_PHASE_DESCEND);
    assert(output.controllers.target_applied);
    assert(!failsafe_input.landing_confirmation_valid);

    input.altitude_m = 0.1f;
    input.position_ned_m.z = -0.1f;
    input.vertical_velocity_m_s = -0.1f;
    input.touchdown_detected = true;
    input.now_us = 200U;
    assert(vp_landing_runtime_step(&guidance, &position, &altitude, &input,
                                   &failsafe_input, &output) == VP_RESULT_OK);
    assert(output.guidance.phase == VP_LANDING_PHASE_TOUCHDOWN_CONFIRM);
    assert(output.controllers.target_applied);
    assert(!failsafe_input.landing_confirmed);

    input.now_us = 300U;
    assert(vp_landing_runtime_step(&guidance, &position, &altitude, &input,
                                   &failsafe_input, &output) == VP_RESULT_OK);
    assert(output.guidance.event == VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(output.guidance.phase == VP_LANDING_PHASE_COMPLETE);
    assert(!output.controllers.target_applied);
    assert(failsafe_input.landing_confirmation_valid);
    assert(failsafe_input.landing_confirmed);

    /* Terminal confirmation remains available for a later safe-output retry. */
    input.navigation_valid = false;
    input.now_us = 400U;
    assert(vp_landing_runtime_step(&guidance, &position, &altitude, &input,
                                   &failsafe_input, &output) == VP_RESULT_OK);
    assert(output.guidance.event == VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(failsafe_input.landing_confirmation_valid);
    assert(failsafe_input.landing_confirmed);
}

int main(void)
{
    test_landing_runtime_composes_targets_and_persistent_confirmation();
    return 0;
}
