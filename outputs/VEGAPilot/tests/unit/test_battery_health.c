#include <assert.h>
#include <math.h>

#include "battery_health.h"
#include "battery_health_binding.h"

static vp_battery_health_config_t test_config(void)
{
    vp_battery_health_config_t config = {0};
    config.required_fields = VP_BATTERY_HAS_VOLTAGE;
    config.maximum_age_us = 100U;
    config.failures_before_fault = 2U;
    config.minimum_voltage_v = 8.0f;
    config.maximum_voltage_v = 13.0f;
    config.critical_voltage_v = 9.6f;
    config.critical_recovery_voltage_v = 10.0f;
    config.warning_voltage_v = 10.5f;
    config.warning_recovery_voltage_v = 10.8f;
    return config;
}

static vp_battery_sample_t sample_at(const vp_time_us_t time_us,
                                     const float voltage_v)
{
    vp_battery_sample_t sample = {0};
    sample.sample_time_us = time_us;
    sample.timestamp_valid = true;
    sample.valid_fields = VP_BATTERY_HAS_VOLTAGE;
    sample.voltage_v = voltage_v;
    return sample;
}

static void observe_voltage(vp_battery_health_t *health,
                           const vp_time_us_t time_us,
                           const float voltage_v)
{
    vp_battery_sample_t sample = sample_at(time_us, voltage_v);
    assert(vp_battery_health_observe(health, VP_RESULT_OK, &sample, time_us) ==
           VP_RESULT_OK);
}

static void test_voltage_policy_and_hysteresis(void)
{
    const vp_battery_health_config_t config = test_config();
    vp_battery_health_t health;
    vp_battery_health_snapshot_t snapshot;

    assert(vp_battery_health_initialize(&config, &health) == VP_RESULT_OK);
    observe_voltage(&health, 0U, 11.0f);
    assert(vp_battery_health_get_snapshot(&health, 0U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.battery_valid);
    assert(snapshot.battery_fresh);
    assert(snapshot.battery_state == VP_BATTERY_STATE_NORMAL);

    observe_voltage(&health, 10U, 10.4f);
    assert(health.battery_state == VP_BATTERY_STATE_LOW);
    observe_voltage(&health, 20U, 10.7f);
    assert(health.battery_state == VP_BATTERY_STATE_LOW);
    observe_voltage(&health, 30U, 10.8f);
    assert(health.battery_state == VP_BATTERY_STATE_NORMAL);

    observe_voltage(&health, 40U, 9.5f);
    assert(health.battery_state == VP_BATTERY_STATE_CRITICAL);
    observe_voltage(&health, 50U, 9.9f);
    assert(health.battery_state == VP_BATTERY_STATE_CRITICAL);
    observe_voltage(&health, 60U, 10.2f);
    assert(health.battery_state == VP_BATTERY_STATE_LOW);

    {
        vp_battery_sample_t sample = sample_at(70U, 11.0f);
        sample.valid_fields |= VP_BATTERY_HAS_STATE;
        sample.state = VP_BATTERY_STATE_CRITICAL;
        assert(vp_battery_health_observe(&health, VP_RESULT_OK, &sample, 70U) ==
               VP_RESULT_OK);
        assert(health.battery_state == VP_BATTERY_STATE_CRITICAL);
    }
}

static void test_invalid_stale_and_failed_samples(void)
{
    const vp_battery_health_config_t config = test_config();
    vp_battery_health_t health;
    vp_battery_health_snapshot_t snapshot;
    vp_battery_sample_t sample;

    assert(vp_battery_health_initialize(&config, &health) == VP_RESULT_OK);
    observe_voltage(&health, 10U, 11.0f);
    assert(vp_battery_health_get_snapshot(&health, 111U, &snapshot) ==
           VP_RESULT_OK);
    assert(snapshot.status == VP_BATTERY_HEALTH_STALE);
    assert(!snapshot.battery_valid);
    assert(snapshot.battery_state == VP_BATTERY_STATE_UNKNOWN);

    sample = sample_at(20U, 11.0f);
    sample.current_a = NAN;
    sample.valid_fields |= VP_BATTERY_HAS_CURRENT;
    assert(vp_battery_health_observe(&health, VP_RESULT_OK, &sample, 20U) ==
           VP_RESULT_OK);
    assert(health.status == VP_BATTERY_HEALTH_DEGRADED);
    assert((health.failure_reasons & VP_BATTERY_FAIL_VALUE) != 0U);

    sample = sample_at(10U, 11.0f);
    assert(vp_battery_health_observe(&health, VP_RESULT_OK, &sample, 20U) ==
           VP_RESULT_OK);
    assert((health.failure_reasons & VP_BATTERY_FAIL_TIMESTAMP) != 0U);
    assert(health.status == VP_BATTERY_HEALTH_FAULT);

    assert(vp_battery_health_observe(&health, VP_RESULT_NOT_READY, 0, 21U) ==
           VP_RESULT_OK);
    assert(health.consecutive_failures == 2U);
    sample = sample_at(22U, 11.0f);
    assert(vp_battery_health_observe(&health, VP_RESULT_OK, &sample, 22U) ==
           VP_RESULT_OK);
    assert(health.status == VP_BATTERY_HEALTH_HEALTHY);
    assert(health.consecutive_failures == 0U);

    assert(vp_battery_health_observe(&health, VP_RESULT_IO_ERROR, 0, 23U) ==
           VP_RESULT_OK);
    assert(health.status == VP_BATTERY_HEALTH_DEGRADED);
    assert(vp_battery_health_observe(&health, VP_RESULT_IO_ERROR, 0, 24U) ==
           VP_RESULT_OK);
    assert(health.status == VP_BATTERY_HEALTH_FAULT);
}

static void test_config_and_failsafe_binding(void)
{
    vp_battery_health_config_t config = test_config();
    vp_battery_health_t health;
    vp_battery_health_snapshot_t snapshot;
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    config.critical_voltage_v = config.warning_voltage_v;
    assert(vp_battery_health_initialize(&config, &health) ==
           VP_RESULT_INVALID_ARGUMENT);
    config = test_config();
    assert(vp_battery_health_initialize(&config, &health) == VP_RESULT_OK);

    observe_voltage(&health, 10U, 11.0f);
    assert(vp_battery_health_get_snapshot(&health, 20U, &snapshot) ==
           VP_RESULT_OK);
    assert(vp_battery_health_bind_snapshot(&snapshot, &readiness,
                                           &failsafe_input) == VP_RESULT_OK);
    assert(readiness.battery_valid);
    assert(failsafe_input.battery_state == VP_FAILSAFE_BATTERY_VALID);

    observe_voltage(&health, 30U, 10.4f);
    assert(vp_battery_health_get_snapshot(&health, 30U, &snapshot) ==
           VP_RESULT_OK);
    assert(vp_battery_health_bind_snapshot(&snapshot, &readiness,
                                           &failsafe_input) == VP_RESULT_OK);
    assert(readiness.battery_valid);
    assert(failsafe_input.battery_state == VP_FAILSAFE_BATTERY_WARNING);

    observe_voltage(&health, 40U, 9.5f);
    assert(vp_battery_health_get_snapshot(&health, 40U, &snapshot) ==
           VP_RESULT_OK);
    assert(vp_battery_health_bind_snapshot(&snapshot, &readiness,
                                           &failsafe_input) == VP_RESULT_OK);
    assert(readiness.battery_valid);
    assert(failsafe_input.battery_state == VP_FAILSAFE_BATTERY_CRITICAL);

    assert(vp_battery_health_get_snapshot(&health, 141U, &snapshot) ==
           VP_RESULT_OK);
    assert(vp_battery_health_bind_snapshot(&snapshot, &readiness,
                                           &failsafe_input) == VP_RESULT_OK);
    assert(!readiness.battery_valid);
    assert(failsafe_input.battery_state == VP_FAILSAFE_BATTERY_UNKNOWN);
}

int main(void)
{
    test_voltage_policy_and_hysteresis();
    test_invalid_stale_and_failed_samples();
    test_config_and_failsafe_binding();
    return 0;
}
