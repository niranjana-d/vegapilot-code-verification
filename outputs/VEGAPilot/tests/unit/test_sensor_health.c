#include <assert.h>
#include <stdint.h>

#include "sensor_health.h"

static vp_sensor_health_t new_health(void)
{
    const vp_sensor_health_config_t config = {0x03U, 1000U, 3U};
    vp_sensor_health_t health;
    assert(vp_sensor_health_initialize(&config, &health) == VP_RESULT_OK);
    return health;
}

static void test_unknown_not_ready_and_fresh_sample(void)
{
    vp_sensor_health_t health = new_health();
    vp_sensor_health_snapshot_t snapshot;
    const vp_sample_header_t header = {0U, true};

    assert(vp_sensor_health_observe(&health, VP_RESULT_NOT_READY, 0, 0U,
                                    50U) == VP_RESULT_OK);
    assert(vp_sensor_health_get_snapshot(&health, 50U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_UNKNOWN);
    assert(vp_sensor_health_observe(&health, VP_RESULT_OK, &header, 0x03U,
                                    50U) == VP_RESULT_OK);
    assert(vp_sensor_health_get_snapshot(&health, 1000U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_HEALTHY);
    assert(snapshot.sample_time_us == 0U);
    assert(snapshot.sample_age_us == 1000U);
    assert(vp_sensor_health_get_snapshot(&health, 1001U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_STALE);
}

static void test_partial_data_failure_stale_and_recovery(void)
{
    vp_sensor_health_t health = new_health();
    vp_sensor_health_snapshot_t snapshot;
    vp_sample_header_t header = {100U, true};

    assert(vp_sensor_health_observe(&health, VP_RESULT_OK, &header, 0x01U,
                                    100U) == VP_RESULT_OK);
    assert(vp_sensor_health_get_snapshot(&health, 100U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_DEGRADED);
    assert(snapshot.sample_time_us == 100U);

    assert(vp_sensor_health_observe(&health, VP_RESULT_IO_ERROR, 0, 0U,
                                    200U) == VP_RESULT_OK);
    assert(vp_sensor_health_observe(&health, VP_RESULT_NOT_READY, 0, 0U,
                                    1200U) == VP_RESULT_OK);
    assert(vp_sensor_health_get_snapshot(&health, 1200U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_STALE);
    assert(snapshot.consecutive_failures == 1U);

    header.sample_time_us = 1200U;
    assert(vp_sensor_health_observe(&health, VP_RESULT_OK, &header, 0x03U,
                                    1200U) == VP_RESULT_OK);
    assert(vp_sensor_health_get_snapshot(&health, 1200U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_HEALTHY);
    assert(snapshot.consecutive_failures == 0U);
}

static void test_bad_timestamps_and_fault_threshold(void)
{
    vp_sensor_health_t health = new_health();
    vp_sensor_health_snapshot_t snapshot;
    vp_sample_header_t header = {200U, true};

    assert(vp_sensor_health_observe(&health, VP_RESULT_OK, &header, 0x03U,
                                    200U) == VP_RESULT_OK);
    header.sample_time_us = 200U;
    assert(vp_sensor_health_observe(&health, VP_RESULT_OK, &header, 0x03U,
                                    201U) == VP_RESULT_OK);
    assert(health.consecutive_failures == 1U);
    header.sample_time_us = 300U;
    assert(vp_sensor_health_observe(&health, VP_RESULT_OK, &header, 0x03U,
                                    201U) == VP_RESULT_OK);
    assert(health.consecutive_failures == 2U);
    assert(vp_sensor_health_observe(&health, VP_RESULT_IO_ERROR, 0, 0U,
                                    301U) == VP_RESULT_OK);
    assert(vp_sensor_health_get_snapshot(&health, 301U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_SENSOR_HEALTH_FAULT);
}

static void test_invalid_configuration(void)
{
    const vp_sensor_health_config_t config = {0U, 1000U, 3U};
    vp_sensor_health_t health;
    assert(vp_sensor_health_initialize(&config, &health) ==
           VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_unknown_not_ready_and_fresh_sample();
    test_partial_data_failure_stale_and_recovery();
    test_bad_timestamps_and_fault_threshold();
    test_invalid_configuration();
    return 0;
}
