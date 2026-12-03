#include "battery_health.h"

#include "../math/math_utils.h"

#define VP_BATTERY_VALID_FIELD_MASK \
    (VP_BATTERY_HAS_VOLTAGE | VP_BATTERY_HAS_CURRENT | \
     VP_BATTERY_HAS_CONSUMED_MAH | VP_BATTERY_HAS_STATE)

static bool config_valid(const vp_battery_health_config_t *config)
{
    return config != 0 &&
           (config->required_fields & VP_BATTERY_HAS_VOLTAGE) != 0U &&
           (config->required_fields & ~VP_BATTERY_VALID_FIELD_MASK) == 0U &&
           config->maximum_age_us > 0U &&
           config->failures_before_fault > 0U &&
           vp_math_f32_is_finite(config->minimum_voltage_v) &&
           vp_math_f32_is_finite(config->maximum_voltage_v) &&
           vp_math_f32_is_finite(config->critical_voltage_v) &&
           vp_math_f32_is_finite(config->critical_recovery_voltage_v) &&
           vp_math_f32_is_finite(config->warning_voltage_v) &&
           vp_math_f32_is_finite(config->warning_recovery_voltage_v) &&
           config->minimum_voltage_v > 0.0f &&
           config->minimum_voltage_v < config->critical_voltage_v &&
           config->critical_voltage_v < config->critical_recovery_voltage_v &&
           config->critical_recovery_voltage_v < config->warning_voltage_v &&
           config->warning_voltage_v < config->warning_recovery_voltage_v &&
           config->warning_recovery_voltage_v <= config->maximum_voltage_v;
}

static void record_failure(vp_battery_health_t *health,
                           const uint32_t reason,
                           const vp_result_t result)
{
    if (health->consecutive_failures < UINT32_MAX)
        health->consecutive_failures++;
    health->failure_reasons |= reason;
    health->last_result = result;
    health->status = health->consecutive_failures >=
                             health->config.failures_before_fault
                         ? VP_BATTERY_HEALTH_FAULT
                         : VP_BATTERY_HEALTH_DEGRADED;
}

static vp_battery_state_t classify_voltage(
    const vp_battery_health_t *health,
    const vp_battery_sample_t *sample)
{
    const float voltage = sample->voltage_v;
    const bool driver_state_valid =
        (sample->valid_fields & VP_BATTERY_HAS_STATE) != 0U;

    if ((driver_state_valid && sample->state == VP_BATTERY_STATE_CRITICAL) ||
        voltage <= health->config.critical_voltage_v ||
        (health->battery_state == VP_BATTERY_STATE_CRITICAL &&
         voltage < health->config.critical_recovery_voltage_v)) {
        return VP_BATTERY_STATE_CRITICAL;
    }
    if ((driver_state_valid && sample->state == VP_BATTERY_STATE_LOW) ||
        voltage <= health->config.warning_voltage_v ||
        ((health->battery_state == VP_BATTERY_STATE_LOW ||
          health->battery_state == VP_BATTERY_STATE_CRITICAL) &&
         voltage < health->config.warning_recovery_voltage_v)) {
        return VP_BATTERY_STATE_LOW;
    }
    return VP_BATTERY_STATE_NORMAL;
}

vp_result_t vp_battery_health_initialize(
    const vp_battery_health_config_t *config,
    vp_battery_health_t *out_health)
{
    if (!config_valid(config) || out_health == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    *out_health = (vp_battery_health_t){0};
    out_health->config = *config;
    out_health->status = VP_BATTERY_HEALTH_UNKNOWN;
    out_health->battery_state = VP_BATTERY_STATE_UNKNOWN;
    out_health->last_result = VP_RESULT_NOT_READY;
    return VP_RESULT_OK;
}

vp_result_t vp_battery_health_observe(
    vp_battery_health_t *health,
    const vp_result_t read_result,
    const vp_battery_sample_t *sample,
    const vp_time_us_t now_us)
{
    if (health == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (read_result == VP_RESULT_NOT_READY) {
        health->last_result = read_result;
        return VP_RESULT_OK;
    }
    if (read_result != VP_RESULT_OK) {
        record_failure(health, VP_BATTERY_FAIL_READ, read_result);
        return VP_RESULT_OK;
    }
    if (sample == 0 || !sample->timestamp_valid ||
        sample->sample_time_us > now_us ||
        (health->has_sample &&
         sample->sample_time_us <= health->last_sample_time_us)) {
        record_failure(health, VP_BATTERY_FAIL_TIMESTAMP,
                       VP_RESULT_DATA_INVALID);
        return VP_RESULT_OK;
    }
    if ((sample->valid_fields & health->config.required_fields) !=
        health->config.required_fields) {
        record_failure(health, VP_BATTERY_FAIL_FIELDS,
                       VP_RESULT_DATA_INVALID);
        return VP_RESULT_OK;
    }
    if ((sample->valid_fields & ~VP_BATTERY_VALID_FIELD_MASK) != 0U) {
        record_failure(health, VP_BATTERY_FAIL_FIELDS,
                       VP_RESULT_DATA_INVALID);
        return VP_RESULT_OK;
    }
    if (!vp_math_f32_is_finite(sample->voltage_v) ||
        sample->voltage_v < health->config.minimum_voltage_v ||
        sample->voltage_v > health->config.maximum_voltage_v ||
        ((sample->valid_fields & VP_BATTERY_HAS_CURRENT) != 0U &&
         (!vp_math_f32_is_finite(sample->current_a) ||
          sample->current_a < 0.0f)) ||
        ((sample->valid_fields & VP_BATTERY_HAS_CONSUMED_MAH) != 0U &&
         (!vp_math_f32_is_finite(sample->consumed_mah) ||
          sample->consumed_mah < 0.0f))) {
        record_failure(health, VP_BATTERY_FAIL_VALUE,
                       VP_RESULT_DATA_INVALID);
        return VP_RESULT_OK;
    }
    if ((sample->valid_fields & VP_BATTERY_HAS_STATE) != 0U &&
        ((int32_t)sample->state < (int32_t)VP_BATTERY_STATE_UNKNOWN ||
         sample->state > VP_BATTERY_STATE_CRITICAL)) {
        record_failure(health, VP_BATTERY_FAIL_STATE,
                       VP_RESULT_DATA_INVALID);
        return VP_RESULT_OK;
    }

    health->has_sample = true;
    health->last_sample_time_us = sample->sample_time_us;
    health->last_valid_fields = sample->valid_fields;
    health->last_sample = *sample;
    health->battery_state = classify_voltage(health, sample);
    health->consecutive_failures = 0U;
    health->failure_reasons = 0U;
    health->last_result = VP_RESULT_OK;
    health->status = VP_BATTERY_HEALTH_HEALTHY;
    return VP_RESULT_OK;
}

vp_result_t vp_battery_health_get_snapshot(
    const vp_battery_health_t *health,
    const vp_time_us_t now_us,
    vp_battery_health_snapshot_t *out_snapshot)
{
    if (health == 0 || out_snapshot == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    *out_snapshot = (vp_battery_health_snapshot_t){0};
    out_snapshot->status = health->status;
    out_snapshot->battery_state = health->battery_state;
    out_snapshot->last_result = health->last_result;
    out_snapshot->failure_reasons = health->failure_reasons;
    out_snapshot->consecutive_failures = health->consecutive_failures;
    out_snapshot->has_sample = health->has_sample;
    out_snapshot->valid_fields = health->last_valid_fields;
    out_snapshot->sample = health->last_sample;
    if (!health->has_sample) return VP_RESULT_OK;

    if (now_us < health->last_sample_time_us) {
        out_snapshot->status = VP_BATTERY_HEALTH_FAULT;
        out_snapshot->battery_state = VP_BATTERY_STATE_UNKNOWN;
        return VP_RESULT_OK;
    }
    out_snapshot->sample_age_us = now_us - health->last_sample_time_us;
    out_snapshot->battery_fresh = out_snapshot->sample_age_us <=
                                  health->config.maximum_age_us;
    out_snapshot->battery_valid = out_snapshot->battery_fresh &&
        health->status == VP_BATTERY_HEALTH_HEALTHY;
    if (!out_snapshot->battery_fresh) {
        out_snapshot->status = VP_BATTERY_HEALTH_STALE;
        out_snapshot->battery_state = VP_BATTERY_STATE_UNKNOWN;
    } else if (health->status != VP_BATTERY_HEALTH_HEALTHY) {
        out_snapshot->battery_state = VP_BATTERY_STATE_UNKNOWN;
    }
    return VP_RESULT_OK;
}
