#include <assert.h>

#include "receiver_health.h"

static vp_receiver_sample_t good_sample(const vp_time_us_t sample_time_us)
{
    vp_receiver_sample_t sample = {0};
    sample.sample_time_us = sample_time_us;
    sample.timestamp_valid = true;
    sample.valid_fields = VP_RC_HAS_ROLL | VP_RC_HAS_PITCH | VP_RC_HAS_YAW |
                          VP_RC_HAS_THROTTLE;
    sample.roll = 0.0f;
    sample.pitch = 0.0f;
    sample.yaw = 0.0f;
    sample.throttle = 0.5f;
    sample.auxiliary_count = 1U;
    sample.auxiliary[0] = 0.5f;
    sample.source_valid = true;
    sample.receiver_failsafe_valid = true;
    return sample;
}

static void test_receiver_validity_freshness_and_recovery(void)
{
    vp_receiver_health_t health;
    vp_receiver_health_snapshot_t snapshot;
    vp_receiver_health_config_t config = {0};
    vp_receiver_sample_t sample;

    config.required_fields = VP_RC_HAS_ROLL | VP_RC_HAS_PITCH | VP_RC_HAS_YAW |
                             VP_RC_HAS_THROTTLE;
    config.required_auxiliary_count = 1U;
    config.maximum_age_us = 1000U;
    config.failures_before_fault = 2U;
    config.valid_frames_to_recover = 2U;
    config.require_failsafe_status = true;
    assert(vp_receiver_health_initialize(&config, &health) == VP_RESULT_OK);
    assert(vp_receiver_health_get_snapshot(&health, 0U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_RECEIVER_HEALTH_UNKNOWN);
    assert(!snapshot.receiver_fresh);

    sample = good_sample(100U);
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 100U) ==
           VP_RESULT_OK);
    assert(vp_receiver_health_get_snapshot(&health, 100U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_RECEIVER_HEALTH_DEGRADED);
    assert(!snapshot.control_input_valid);

    sample = good_sample(200U);
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 200U) ==
           VP_RESULT_OK);
    assert(vp_receiver_health_get_snapshot(&health, 200U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_RECEIVER_HEALTH_HEALTHY);
    assert(snapshot.receiver_valid && snapshot.receiver_fresh);
    assert(snapshot.receiver_healthy && snapshot.control_input_valid);

    assert(vp_receiver_health_get_snapshot(&health, 1201U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_RECEIVER_HEALTH_STALE);
    assert(snapshot.receiver_valid && !snapshot.receiver_fresh);
    assert(!snapshot.receiver_healthy && !snapshot.control_input_valid);

    assert(vp_receiver_health_observe(&health, VP_RESULT_NOT_READY, 0,
                                      1201U) == VP_RESULT_OK);
    assert(health.status == VP_RECEIVER_HEALTH_STALE);
    sample = good_sample(1300U);
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 1300U) ==
           VP_RESULT_OK);
    assert(health.status == VP_RECEIVER_HEALTH_DEGRADED);

    sample = good_sample(1400U);
    sample.throttle = 1.1f;
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 1400U) ==
           VP_RESULT_OK);
    assert(health.status == VP_RECEIVER_HEALTH_DEGRADED);
    assert((health.failure_reasons & VP_RECEIVER_FAIL_RANGE) != 0U);

    sample = good_sample(1500U);
    sample.receiver_failsafe = true;
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 1500U) ==
           VP_RESULT_OK);
    assert(health.status == VP_RECEIVER_HEALTH_FAULT);
    assert((health.failure_reasons & VP_RECEIVER_FAIL_FAILSAFE_ACTIVE) != 0U);

    sample = good_sample(1600U);
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 1600U) ==
           VP_RESULT_OK);
    assert(health.status == VP_RECEIVER_HEALTH_DEGRADED);
    sample = good_sample(1700U);
    assert(vp_receiver_health_observe(&health, VP_RESULT_OK, &sample, 1700U) ==
           VP_RESULT_OK);
    assert(health.status == VP_RECEIVER_HEALTH_HEALTHY);
}

int main(void)
{
    test_receiver_validity_freshness_and_recovery();
    return 0;
}
