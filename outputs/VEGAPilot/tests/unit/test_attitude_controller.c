#include <assert.h>
#include <math.h>

#include "attitude_controller.h"
#include "math_utils.h"

static vp_attitude_controller_t make_controller(void)
{
    const vp_attitude_controller_config_t config = {
        {2.0f, 2.0f, 1.0f}, {1.0f, 1.0f, 0.5f}, 0.001f,
    };
    vp_attitude_controller_t controller;
    assert(vp_attitude_controller_initialize(&config, &controller) ==
           VP_RESULT_OK);
    return controller;
}

static void test_identity_and_quaternion_sign_equivalence(void)
{
    vp_attitude_controller_t controller = make_controller();
    vp_attitude_controller_output_t output;
    const vp_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    assert(vp_attitude_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_attitude_controller_step(&controller, identity, identity,
                                       &output) == VP_RESULT_OK);
    assert(output.desired_rate_body_frd_rad_s.x == 0.0f);
    assert(output.desired_rate_body_frd_rad_s.y == 0.0f);
    assert(output.desired_rate_body_frd_rad_s.z == 0.0f);

    assert(vp_attitude_controller_step(
               &controller, (vp_quatf_t){-identity.w, 0.0f, 0.0f, 0.0f},
               identity, &output) == VP_RESULT_OK);
    assert(output.desired_rate_body_frd_rad_s.x == 0.0f);
    assert(output.desired_rate_body_frd_rad_s.y == 0.0f);
    assert(output.desired_rate_body_frd_rad_s.z == 0.0f);
}

static void test_axis_rate_generation_and_saturation(void)
{
    vp_attitude_controller_t controller = make_controller();
    vp_attitude_controller_output_t output;
    const vp_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    const vp_quatf_t desired_yaw_90 = {
        cosf(VP_MATH_PI_F / 4.0f), 0.0f, 0.0f, sinf(VP_MATH_PI_F / 4.0f),
    };
    assert(vp_attitude_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_attitude_controller_step(&controller, desired_yaw_90, identity,
                                       &output) == VP_RESULT_OK);
    assert(output.desired_rate_body_frd_rad_s.z == 0.5f);
    assert(output.limited_axes == VP_ATTITUDE_LIMITED_YAW);
}

static void test_invalid_quaternion_and_hold_reset(void)
{
    vp_attitude_controller_t controller = make_controller();
    vp_attitude_controller_output_t output;
    const vp_quatf_t identity = {1.0f, 0.0f, 0.0f, 0.0f};
    assert(vp_attitude_controller_step(&controller, identity, identity,
                                       &output) == VP_RESULT_NOT_READY);
    assert(vp_attitude_controller_set_enabled(&controller, true) == VP_RESULT_OK);
    assert(vp_attitude_controller_step(&controller,
                                       (vp_quatf_t){0.0f, 0.0f, 0.0f, 0.0f},
                                       identity, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(vp_attitude_controller_step(&controller, identity, identity,
                                       &output) == VP_RESULT_OK);
    assert(vp_attitude_controller_set_hold(&controller, true) == VP_RESULT_OK);
    assert(vp_attitude_controller_step(&controller, identity,
                                       (vp_quatf_t){0.0f, 0.0f, 0.0f, 0.0f},
                                       &output) == VP_RESULT_OK);
    assert(output.held);
    assert(vp_attitude_controller_reset(&controller) == VP_RESULT_OK);
}

int main(void)
{
    test_identity_and_quaternion_sign_equivalence();
    test_axis_rate_generation_and_saturation();
    test_invalid_quaternion_and_hold_reset();
    return 0;
}
