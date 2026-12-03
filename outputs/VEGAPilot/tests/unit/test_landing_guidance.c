#include <assert.h>
#include <math.h>

#include "landing_controller_binding.h"
#include "landing_guidance.h"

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

static void test_descent_flare_and_touchdown_confirmation(void)
{
    vp_navigation_t navigation;
    vp_landing_guidance_t landing;
    vp_landing_guidance_output_t output;
    const vp_landing_guidance_config_t config = {
        1.0f, 2.0f, 1.0f, 0.2f, 0.3f, 0.1f, 500000U, 20000000U};
    vp_landing_guidance_input_t input = {
        true, true, true, false, {0.5f, 0.0f, -5.0f}, 5.0f, 0.0f,
        0.1f, 100U};

    initialize_navigation(&navigation);
    assert(vp_landing_guidance_initialize(&config, &landing) == VP_RESULT_OK);
    assert(vp_landing_guidance_start(&landing, &navigation,
                                     input.position_ned_m, input.altitude_m,
                                     0.0f, 10U) == VP_RESULT_OK);

    assert(vp_landing_guidance_step(&landing, &input, &output) ==
           VP_RESULT_OK);
    assert(output.target_valid);
    assert(output.phase == VP_LANDING_PHASE_DESCEND);
    assert(fabsf(output.target_altitude_m - 4.9f) < 0.0001f);
    assert(output.horizontal_target_ned_m.x == 0.0f);

    input.altitude_m = 1.0f;
    input.position_ned_m.z = -1.0f;
    input.now_us = 200U;
    assert(vp_landing_guidance_step(&landing, &input, &output) ==
           VP_RESULT_OK);
    assert(output.phase == VP_LANDING_PHASE_FLARE);

    input.altitude_m = 0.1f;
    input.position_ned_m.z = -0.1f;
    input.vertical_velocity_m_s = -0.1f;
    input.touchdown_detected = true;
    input.now_us = 300U;
    assert(vp_landing_guidance_step(&landing, &input, &output) ==
           VP_RESULT_OK);
    assert(output.phase == VP_LANDING_PHASE_TOUCHDOWN_CONFIRM);
    assert(output.event == VP_LANDING_EVENT_NONE);

    input.now_us = 500300U;
    assert(vp_landing_guidance_step(&landing, &input, &output) ==
           VP_RESULT_OK);
    assert(output.phase == VP_LANDING_PHASE_COMPLETE);
    assert(output.event == VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(!output.target_valid);
    input.navigation_valid = false;
    input.now_us = 500400U;
    assert(vp_landing_guidance_step(&landing, &input, &output) ==
           VP_RESULT_OK);
    assert(output.phase == VP_LANDING_PHASE_COMPLETE);
    assert(output.event == VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED);
    assert(!output.target_valid);
}

static void test_landing_targets_bind_to_bounded_controllers(void)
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
    vp_position_controller_t position;
    vp_altitude_controller_t altitude;
    vp_landing_guidance_output_t guidance = {0};
    vp_landing_controller_binding_input_t input = {0};
    vp_landing_controller_binding_output_t output = {0};
    vp_position_controller_t position_before;
    vp_altitude_controller_t altitude_before;

    assert(vp_position_controller_initialize(&position_config, &position) ==
           VP_RESULT_OK);
    assert(vp_position_controller_set_enabled(&position, true) == VP_RESULT_OK);
    assert(vp_altitude_controller_initialize(&altitude_config, &altitude) ==
           VP_RESULT_OK);
    assert(vp_altitude_controller_set_enabled(&altitude, true) == VP_RESULT_OK);

    guidance.phase = VP_LANDING_PHASE_DESCEND;
    guidance.target_valid = true;
    guidance.horizontal_target_ned_m = (vp_vec3f_t){0.0f, 0.0f, 0.0f};
    guidance.target_altitude_m = 4.9f;
    input.navigation_valid = true;
    input.altitude_valid = true;
    input.vertical_state_valid = true;
    input.position_ned_m = (vp_vec3f_t){0.5f, 0.0f, -5.0f};
    input.altitude_m = 5.0f;
    input.dt_s = 0.05f;

    assert(vp_landing_controller_binding_step(
               &position, &altitude, &guidance, &input, &output) ==
           VP_RESULT_OK);
    assert(output.target_applied);
    assert(output.position.velocity_setpoint_ned_m_s.x < 0.0f);
    assert(output.position.velocity_setpoint_ned_m_s.z == 0.0f);
    assert(output.altitude.vertical_velocity_setpoint_m_s < 0.0f);

    position_before = position;
    altitude_before = altitude;
    guidance.target_altitude_m = NAN;
    assert(vp_landing_controller_binding_step(
               &position, &altitude, &guidance, &input, &output) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(position.previous_velocity_setpoint_ned_m_s.x ==
           position_before.previous_velocity_setpoint_ned_m_s.x);
    assert(position.axis[VP_POSITION_AXIS_NORTH].previous_measurement ==
           position_before.axis[VP_POSITION_AXIS_NORTH].previous_measurement);
    assert(altitude.altitude.previous_measurement ==
           altitude_before.altitude.previous_measurement);
    assert(altitude.vertical_velocity.previous_measurement ==
           altitude_before.vertical_velocity.previous_measurement);

    guidance.phase = VP_LANDING_PHASE_COMPLETE;
    guidance.event = VP_LANDING_EVENT_TOUCHDOWN_CONFIRMED;
    guidance.target_valid = false;
    assert(vp_landing_controller_binding_step(
               &position, &altitude, &guidance, &input, &output) ==
           VP_RESULT_NOT_READY);
}

int main(void)
{
    test_descent_flare_and_touchdown_confirmation();
    test_landing_targets_bind_to_bounded_controllers();
    return 0;
}
