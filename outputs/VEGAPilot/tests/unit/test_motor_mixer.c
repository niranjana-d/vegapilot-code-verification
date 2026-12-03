#include <assert.h>

#include "motor_mixer.h"

static vp_motor_mixer_config_t make_config(void)
{
    vp_motor_mixer_config_t config = {0};
    const vp_vec3f_t contribution[VP_MOTOR_COUNT] = {
        {1.0f, 1.0f, 1.0f}, {-1.0f, 1.0f, -1.0f},
        {-1.0f, -1.0f, 1.0f}, {1.0f, -1.0f, -1.0f},
    };
    unsigned int i;
    config.minimum_demand = 0.05f;
    config.maximum_demand = 0.95f;
    for (i = 0U; i < VP_MOTOR_COUNT; ++i) {
        config.motor[i].actuator_index = i;
        config.motor[i].rotation = (i % 2U) ? VP_MOTOR_ROTATION_CCW
                                             : VP_MOTOR_ROTATION_CW;
        config.motor[i].control_contribution = contribution[i];
    }
    return config;
}

static void test_safe_disarmed_and_bounded_armed_mix(void)
{
    vp_motor_mixer_t mixer;
    vp_motor_mixer_output_t output;
    const vp_motor_mixer_config_t config = make_config();
    unsigned int i;
    assert(vp_motor_mixer_initialize(&config, &mixer) == VP_RESULT_OK);
    assert(vp_motor_mixer_step(&mixer, 0.5f, (vp_vec3f_t){0.2f, -0.3f, 0.1f},
                               false, &output) == VP_RESULT_OK);
    assert(!output.actuator_command.enabled);
    for (i = 0U; i < VP_MOTOR_COUNT; ++i) {
        assert(output.actuator_command.motor_demand[i] == 0.0f);
    }
    assert(vp_motor_mixer_step(&mixer, 0.5f, (vp_vec3f_t){0.2f, -0.3f, 0.1f},
                               true, &output) == VP_RESULT_OK);
    assert(output.actuator_command.enabled);
    for (i = 0U; i < VP_MOTOR_COUNT; ++i) {
        assert(output.actuator_command.motor_demand[i] >= config.minimum_demand);
        assert(output.actuator_command.motor_demand[i] <= config.maximum_demand);
    }
}

static void test_invalid_geometry_mapping_rejected(void)
{
    vp_motor_mixer_t mixer;
    vp_motor_mixer_config_t config = make_config();
    config.motor[3].actuator_index = config.motor[2].actuator_index;
    assert(vp_motor_mixer_initialize(&config, &mixer) ==
           VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_safe_disarmed_and_bounded_armed_mix();
    test_invalid_geometry_mapping_rejected();
    return 0;
}
