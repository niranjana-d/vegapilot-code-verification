#include <assert.h>
#include <math.h>
#include <string.h>

#include "manual_control.h"

static vp_manual_control_config_t make_config(void)
{
    const vp_manual_control_config_t config = {
        50000U, 0.6f, 0.5f, 1.0f, 0.1f, 0.9f, 0.05f, 0.3f, 1.0f, -1.0f,
        1.0f};
    return config;
}

static vp_receiver_sample_t make_sample(void)
{
    vp_receiver_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.sample_time_us = 10000U;
    sample.timestamp_valid = true;
    sample.valid_fields = VP_RC_HAS_ROLL | VP_RC_HAS_PITCH | VP_RC_HAS_YAW |
                         VP_RC_HAS_THROTTLE;
    sample.source_valid = true;
    sample.receiver_failsafe_valid = true;
    sample.roll = 0.02f;
    sample.pitch = 1.0f;
    sample.yaw = -0.5f;
    sample.throttle = 0.5f;
    return sample;
}

static vp_receiver_health_snapshot_t make_health(
    const vp_receiver_sample_t *sample)
{
    vp_receiver_health_snapshot_t health;
    memset(&health, 0, sizeof(health));
    health.status = VP_RECEIVER_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.receiver_valid = true;
    health.receiver_fresh = true;
    health.receiver_healthy = true;
    health.control_input_valid = true;
    health.sample_time_us = sample->sample_time_us;
    health.valid_fields = sample->valid_fields;
    return health;
}

static void test_maps_valid_receiver_to_bounded_commands(void)
{
    const vp_manual_control_config_t config = make_config();
    const vp_receiver_sample_t sample = make_sample();
    const vp_receiver_health_snapshot_t health = make_health(&sample);
    vp_manual_control_setpoint_t setpoint;
    assert(vp_manual_control_map(&config, &sample, &health, 20000U,
                                 &setpoint) == VP_RESULT_OK);
    assert(setpoint.valid);
    assert(setpoint.roll_rad == 0.0f);
    assert(setpoint.pitch_rad == -config.maximum_pitch_rad);
    assert(setpoint.yaw_rate_rad_s < 0.0f);
    assert(fabsf(setpoint.yaw_rate_rad_s) < config.maximum_yaw_rate_rad_s);
    assert(fabsf(setpoint.throttle_normalized - 0.5f) < 1.0e-6f);
    assert(setpoint.sample_time_us == sample.sample_time_us);
}

static void test_rejects_stale_failsafe_or_inconsistent_sample(void)
{
    const vp_manual_control_config_t config = make_config();
    vp_receiver_sample_t sample = make_sample();
    vp_receiver_health_snapshot_t health = make_health(&sample);
    vp_manual_control_setpoint_t setpoint;

    assert(vp_manual_control_map(&config, &sample, &health, 70000U,
                                 &setpoint) == VP_RESULT_NOT_READY);
    assert(!setpoint.valid);

    sample = make_sample();
    health = make_health(&sample);
    sample.receiver_failsafe = true;
    assert(vp_manual_control_map(&config, &sample, &health, 20000U,
                                 &setpoint) == VP_RESULT_NOT_READY);
    assert(!setpoint.valid);

    sample = make_sample();
    health = make_health(&sample);
    sample.roll = 1.1f;
    assert(vp_manual_control_map(&config, &sample, &health, 20000U,
                                 &setpoint) == VP_RESULT_DATA_INVALID);
    assert(!setpoint.valid);
}

static void test_rejects_invalid_mapping_configuration(void)
{
    vp_manual_control_config_t config = make_config();
    vp_receiver_sample_t sample = make_sample();
    vp_receiver_health_snapshot_t health = make_health(&sample);
    vp_manual_control_setpoint_t setpoint;
    config.roll_sign = 0.0f;
    assert(vp_manual_control_map(&config, &sample, &health, 20000U,
                                 &setpoint) == VP_RESULT_DATA_INVALID);
}

int main(void)
{
    test_maps_valid_receiver_to_bounded_commands();
    test_rejects_stale_failsafe_or_inconsistent_sample();
    test_rejects_invalid_mapping_configuration();
    return 0;
}
