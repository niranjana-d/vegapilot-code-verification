#include "receiver_health.h"

#include "../math/math_utils.h"

#define VP_RECEIVER_KNOWN_FIELDS \
    (VP_RC_HAS_ROLL | VP_RC_HAS_PITCH | VP_RC_HAS_YAW | VP_RC_HAS_THROTTLE)

static void increment_saturating(uint32_t *value)
{
    if (*value < UINT32_MAX) (*value)++;
}

static void record_bad_frame(vp_receiver_health_t *health,
                             const uint32_t reasons,
                             const bool immediate_fault)
{
    health->failure_reasons = reasons;
    health->consecutive_valid_frames = 0U;
    increment_saturating(&health->consecutive_failures);
    health->status = immediate_fault ||
                             health->consecutive_failures >=
                                 health->config.failures_before_fault
                         ? VP_RECEIVER_HEALTH_FAULT
                         : VP_RECEIVER_HEALTH_DEGRADED;
    health->last_result = VP_RESULT_DATA_INVALID;
}

static uint32_t validate_sample(const vp_receiver_health_t *health,
                                const vp_receiver_sample_t *sample)
{
    uint32_t reasons = 0U;
    const uint32_t present_required =
        sample->valid_fields & health->config.required_fields;

    if (!sample->source_valid) reasons |= VP_RECEIVER_FAIL_SOURCE;
    if ((sample->valid_fields & ~((uint32_t)VP_RECEIVER_KNOWN_FIELDS)) != 0U)
        reasons |= VP_RECEIVER_FAIL_CHANNELS;
    if ((present_required & health->config.required_fields) !=
        health->config.required_fields) {
        reasons |= VP_RECEIVER_FAIL_CHANNELS;
    }
    if (sample->auxiliary_count > VP_RECEIVER_AUX_COUNT ||
        sample->auxiliary_count < health->config.required_auxiliary_count) {
        reasons |= VP_RECEIVER_FAIL_AUXILIARY;
    }
    if (health->config.require_failsafe_status &&
        !sample->receiver_failsafe_valid) {
        reasons |= VP_RECEIVER_FAIL_FAILSAFE_STATUS;
    }
    if (sample->receiver_failsafe_valid && sample->receiver_failsafe) {
        reasons |= VP_RECEIVER_FAIL_FAILSAFE_ACTIVE;
    }

    if ((sample->valid_fields & VP_RC_HAS_ROLL) != 0U &&
        (!vp_math_f32_is_finite(sample->roll) || sample->roll < -1.0f ||
         sample->roll > 1.0f)) {
        reasons |= VP_RECEIVER_FAIL_RANGE;
    }
    if ((sample->valid_fields & VP_RC_HAS_PITCH) != 0U &&
        (!vp_math_f32_is_finite(sample->pitch) || sample->pitch < -1.0f ||
         sample->pitch > 1.0f)) {
        reasons |= VP_RECEIVER_FAIL_RANGE;
    }
    if ((sample->valid_fields & VP_RC_HAS_YAW) != 0U &&
        (!vp_math_f32_is_finite(sample->yaw) || sample->yaw < -1.0f ||
         sample->yaw > 1.0f)) {
        reasons |= VP_RECEIVER_FAIL_RANGE;
    }
    if ((sample->valid_fields & VP_RC_HAS_THROTTLE) != 0U &&
        (!vp_math_f32_is_finite(sample->throttle) || sample->throttle < 0.0f ||
         sample->throttle > 1.0f)) {
        reasons |= VP_RECEIVER_FAIL_RANGE;
    }
    if (sample->auxiliary_count <= VP_RECEIVER_AUX_COUNT) {
        uint8_t i;
        for (i = 0U; i < sample->auxiliary_count; ++i) {
            if (!vp_math_f32_is_finite(sample->auxiliary[i]) ||
                sample->auxiliary[i] < 0.0f || sample->auxiliary[i] > 1.0f) {
                reasons |= VP_RECEIVER_FAIL_RANGE;
                break;
            }
        }
    }
    return reasons;
}

vp_result_t vp_receiver_health_initialize(
    const vp_receiver_health_config_t *config,
    vp_receiver_health_t *out_health)
{
    if (config == 0 || out_health == 0 || config->required_fields == 0U ||
        (config->required_fields & ~((uint32_t)VP_RECEIVER_KNOWN_FIELDS)) != 0U ||
        config->required_auxiliary_count > VP_RECEIVER_AUX_COUNT ||
        config->maximum_age_us == 0U || config->failures_before_fault == 0U ||
        config->valid_frames_to_recover == 0U) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    *out_health = (vp_receiver_health_t){0};
    out_health->config = *config;
    out_health->status = VP_RECEIVER_HEALTH_UNKNOWN;
    out_health->last_result = VP_RESULT_NOT_READY;
    return VP_RESULT_OK;
}

vp_result_t vp_receiver_health_observe(
    vp_receiver_health_t *health,
    const vp_result_t read_result,
    const vp_receiver_sample_t *sample,
    const vp_time_us_t now_us)
{
    uint32_t reasons;
    bool timestamp_valid;

    if (health == 0) return VP_RESULT_INVALID_ARGUMENT;
    if (health->has_sample) {
        if (now_us < health->last_sample_time_us) {
            health->status = VP_RECEIVER_HEALTH_FAULT;
            health->failure_reasons |= VP_RECEIVER_FAIL_TIMESTAMP;
            health->consecutive_valid_frames = 0U;
        } else if (now_us - health->last_sample_time_us >
                   health->config.maximum_age_us) {
            if (health->status != VP_RECEIVER_HEALTH_FAULT)
                health->status = VP_RECEIVER_HEALTH_STALE;
            health->consecutive_valid_frames = 0U;
        }
    }
    if (read_result == VP_RESULT_NOT_READY) {
        health->last_result = VP_RESULT_NOT_READY;
        return VP_RESULT_OK;
    }
    if (read_result != VP_RESULT_OK) {
        health->last_result = read_result;
        record_bad_frame(health, VP_RECEIVER_FAIL_READ, false);
        health->last_result = read_result;
        return VP_RESULT_OK;
    }
    if (sample == 0) return VP_RESULT_INVALID_ARGUMENT;

    timestamp_valid = sample->timestamp_valid &&
                      sample->sample_time_us <= now_us &&
                      (!health->has_sample ||
                       sample->sample_time_us > health->last_sample_time_us);
    if (!timestamp_valid) {
        record_bad_frame(health, VP_RECEIVER_FAIL_TIMESTAMP, false);
        return VP_RESULT_OK;
    }

    health->has_sample = true;
    health->last_sample_time_us = sample->sample_time_us;
    health->last_valid_fields = sample->valid_fields;
    health->last_auxiliary_count = sample->auxiliary_count;
    reasons = validate_sample(health, sample);
    if (reasons != 0U) {
        record_bad_frame(health, reasons,
                         (reasons & VP_RECEIVER_FAIL_FAILSAFE_ACTIVE) != 0U);
        return VP_RESULT_OK;
    }

    health->last_result = VP_RESULT_OK;
    health->failure_reasons = 0U;
    health->consecutive_failures = 0U;
    increment_saturating(&health->consecutive_valid_frames);
    health->status = health->consecutive_valid_frames >=
                             health->config.valid_frames_to_recover
                         ? VP_RECEIVER_HEALTH_HEALTHY
                         : VP_RECEIVER_HEALTH_DEGRADED;
    return VP_RESULT_OK;
}

vp_result_t vp_receiver_health_get_snapshot(
    const vp_receiver_health_t *health,
    const vp_time_us_t now_us,
    vp_receiver_health_snapshot_t *out_snapshot)
{
    vp_receiver_health_snapshot_t snapshot = {0};

    if (health == 0 || out_snapshot == 0) return VP_RESULT_INVALID_ARGUMENT;
    snapshot.status = health->status;
    snapshot.last_result = health->last_result;
    snapshot.failure_reasons = health->failure_reasons;
    snapshot.consecutive_failures = health->consecutive_failures;
    snapshot.has_sample = health->has_sample;
    snapshot.sample_time_us = health->last_sample_time_us;
    snapshot.valid_fields = health->last_valid_fields;
    snapshot.auxiliary_count = health->last_auxiliary_count;
    snapshot.receiver_valid = health->status == VP_RECEIVER_HEALTH_HEALTHY;

    if (health->has_sample) {
        if (now_us >= health->last_sample_time_us) {
            snapshot.sample_age_us = now_us - health->last_sample_time_us;
            snapshot.receiver_fresh =
                snapshot.sample_age_us <= health->config.maximum_age_us;
        } else {
            snapshot.status = VP_RECEIVER_HEALTH_FAULT;
            snapshot.failure_reasons |= VP_RECEIVER_FAIL_TIMESTAMP;
        }
    }
    if (health->has_sample && !snapshot.receiver_fresh &&
        snapshot.status != VP_RECEIVER_HEALTH_FAULT)
        snapshot.status = VP_RECEIVER_HEALTH_STALE;
    snapshot.receiver_healthy = snapshot.receiver_valid &&
                                 snapshot.receiver_fresh;
    snapshot.control_input_valid = snapshot.receiver_healthy &&
        (snapshot.valid_fields & health->config.required_fields) ==
            health->config.required_fields &&
        snapshot.auxiliary_count >= health->config.required_auxiliary_count;
    *out_snapshot = snapshot;
    return VP_RESULT_OK;
}
