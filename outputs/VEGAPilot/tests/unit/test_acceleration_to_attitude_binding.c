#include <assert.h>
#include <math.h>
#include <string.h>

#include "../../firmware/system/acceleration_to_attitude_binding.h"
#include "../../firmware/math/math_utils.h"

typedef struct {
    float scale;
    float achieved_scale;
    bool corrupt_collective;
    uint32_t calls;
    float last_requested_acceleration;
} thrust_map_context_t;

static vp_result_t map_thrust(void *context,
                              float requested_thrust_acceleration_m_s2,
                              float *out_collective_thrust_normalized)
{
    thrust_map_context_t *map = (thrust_map_context_t *)context;
    map->calls++;
    map->last_requested_acceleration = requested_thrust_acceleration_m_s2;
    *out_collective_thrust_normalized = map->corrupt_collective
        ? 1.5f
        : requested_thrust_acceleration_m_s2 * map->scale;
    return VP_RESULT_OK;
}

static vp_result_t thrust_from_collective(void *context,
                                          float collective_thrust_normalized,
                                          float *out_thrust_acceleration_m_s2)
{
    thrust_map_context_t *map = (thrust_map_context_t *)context;
    *out_thrust_acceleration_m_s2 = collective_thrust_normalized /
                                    map->scale * map->achieved_scale;
    return VP_RESULT_OK;
}

static vp_acceleration_to_attitude_config_t make_config(
    thrust_map_context_t *map)
{
    vp_acceleration_to_attitude_config_t config;
    memset(&config, 0, sizeof(config));
    config.gravity_m_s2 = 9.81f;
    config.maximum_tilt_rad = 0.5f;
    config.minimum_vertical_thrust_acceleration_m_s2 = 0.5f;
    config.minimum_quaternion_norm = 0.001f;
    config.map_thrust_acceleration = map_thrust;
    config.get_thrust_acceleration_for_collective = thrust_from_collective;
    config.thrust_map_context = map;
    return config;
}

static void test_hover_and_yaw_mapping(void)
{
    thrust_map_context_t map = {0};
    vp_acceleration_to_attitude_config_t config = make_config(&map);
    vp_acceleration_to_attitude_binding_t binding;
    vp_acceleration_to_attitude_input_t input = {0};
    vp_acceleration_to_attitude_output_t output;
    memset(&output, 0, sizeof(output));
    map.scale = 0.05f;
    map.achieved_scale = 1.0f;

    assert(vp_acceleration_to_attitude_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input.desired_yaw_rad = 1.57079632679f;
    assert(vp_acceleration_to_attitude_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(fabsf(output.desired_attitude_body_to_ned.w - 0.7071067f) < 0.001f);
    assert(fabsf(output.desired_attitude_body_to_ned.z - 0.7071067f) < 0.001f);
    assert(fabsf(output.collective_thrust_normalized - 0.4905f) < 0.001f);
    assert(fabsf(output.achieved_acceleration_ned_m_s2.z) < 0.001f);
    assert(!output.tilt_limited);
    assert(map.calls == 1U);
}

static void test_tilt_and_thrust_are_bounded_and_trackable(void)
{
    thrust_map_context_t map = {0};
    vp_acceleration_to_attitude_config_t config = make_config(&map);
    vp_acceleration_to_attitude_binding_t binding;
    vp_acceleration_to_attitude_input_t input = {0};
    vp_acceleration_to_attitude_output_t output;
    float tilt_rad;
    map.scale = 0.05f;
    map.achieved_scale = 0.9f;

    assert(vp_acceleration_to_attitude_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);
    input.desired_acceleration_ned_m_s2.x = 100.0f;
    assert(vp_acceleration_to_attitude_binding_step(&binding, &input, &output) ==
           VP_RESULT_OK);
    assert(output.tilt_limited);
    tilt_rad = 2.0f * atan2f(fabsf(output.desired_attitude_body_to_ned.y),
                             fabsf(output.desired_attitude_body_to_ned.w));
    assert(tilt_rad <= config.maximum_tilt_rad + 0.001f);
    assert(output.desired_acceleration_ned_m_s2.x < 100.0f);
    assert(output.achieved_thrust_acceleration_m_s2 <
           output.requested_thrust_acceleration_m_s2);
    assert(isfinite(output.achieved_acceleration_ned_m_s2.x));
    assert(map.calls == 1U);
    assert(vp_acceleration_to_attitude_binding_apply_mixer_feedback(
               &binding, output.collective_thrust_normalized * 0.8f,
               &output) == VP_RESULT_OK);
    assert(output.collective_thrust_normalized <
           output.requested_thrust_acceleration_m_s2 * map.scale);
    assert(output.achieved_thrust_acceleration_m_s2 <
           map.last_requested_acceleration * map.achieved_scale);
}

static void test_rejects_unachievable_vertical_command_and_bad_map(void)
{
    thrust_map_context_t map = {0};
    vp_acceleration_to_attitude_config_t config = make_config(&map);
    vp_acceleration_to_attitude_binding_t binding;
    vp_acceleration_to_attitude_input_t input = {0};
    vp_acceleration_to_attitude_output_t output;
    memset(&output, 0xA5, sizeof(output));
    map.scale = 0.05f;
    map.achieved_scale = 1.0f;
    assert(vp_acceleration_to_attitude_binding_initialize(&config, &binding) ==
           VP_RESULT_OK);

    input.desired_acceleration_ned_m_s2.z = 10.0f;
    assert(vp_acceleration_to_attitude_binding_step(&binding, &input, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(map.calls == 0U);

    input.desired_acceleration_ned_m_s2.z = 0.0f;
    map.corrupt_collective = true;
    assert(vp_acceleration_to_attitude_binding_step(&binding, &input, &output) ==
           VP_RESULT_DATA_INVALID);
    assert(map.calls == 1U);
    assert(((const unsigned char *)&output)[0] == 0xA5U);
}

int main(void)
{
    test_hover_and_yaw_mapping();
    test_tilt_and_thrust_are_bounded_and_trackable();
    test_rejects_unachievable_vertical_command_and_bad_map();
    return 0;
}
