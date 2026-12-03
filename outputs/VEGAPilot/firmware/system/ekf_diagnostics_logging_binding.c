#include "ekf_diagnostics_logging_binding.h"

#include <string.h>

static uint32_t read_counter(const vp_ekf_output_t *estimator,
                             uint32_t source)
{
    switch (source) {
    case VP_EKF_LOG_REJECTION_IMU:
        return estimator->rejected_imu_samples;
    case VP_EKF_LOG_REJECTION_GNSS_POSITION:
        return estimator->rejected_gnss_position_updates;
    case VP_EKF_LOG_REJECTION_GNSS_VELOCITY:
        return estimator->rejected_gnss_velocity_updates;
    case VP_EKF_LOG_REJECTION_BAROMETER:
        return estimator->rejected_baro_altitude_updates;
    case VP_EKF_LOG_REJECTION_STATIONARY_VELOCITY:
        return estimator->rejected_stationary_velocity_updates;
    case VP_EKF_LOG_REJECTION_COMPASS_YAW:
        return estimator->rejected_compass_yaw_updates;
    default:
        return 0U;
    }
}

static void write_u32_le(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
    destination[2] = (uint8_t)(value >> 16U);
    destination[3] = (uint8_t)(value >> 24U);
}

vp_result_t vp_ekf_diagnostics_logging_binding_init(
    vp_ekf_diagnostics_logging_binding_t *binding)
{
    if (binding == NULL) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(binding, 0, sizeof(*binding));
    binding->initialized = true;
    return VP_RESULT_OK;
}

vp_result_t vp_ekf_diagnostics_logging_binding_observe(
    vp_ekf_diagnostics_logging_binding_t *binding,
    const vp_ekf_output_t *estimator,
    vp_logging_t *logging)
{
    uint32_t source;
    if (binding == NULL || estimator == NULL || logging == NULL ||
        !binding->initialized) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    if (!logging->initialized) {
        return VP_RESULT_NOT_READY;
    }
    if (estimator->health < VP_EKF_HEALTH_UNINITIALIZED ||
        estimator->health > VP_EKF_HEALTH_FAULT) {
        return VP_RESULT_DATA_INVALID;
    }
    if (estimator->health == VP_EKF_HEALTH_UNINITIALIZED) {
        return VP_RESULT_NOT_READY;
    }
    if (!binding->has_baseline) {
        for (source = 0U; source < VP_EKF_LOG_REJECTION_SOURCE_COUNT;
             source++) {
            binding->reported_count[source] = read_counter(estimator, source);
        }
        binding->has_baseline = true;
        return VP_RESULT_OK;
    }

    for (source = 0U; source < VP_EKF_LOG_REJECTION_SOURCE_COUNT; source++) {
        const uint32_t current = read_counter(estimator, source);
        const uint32_t previous = binding->reported_count[source];
        vp_log_record_t record;
        vp_result_t result;
        if (current < previous) {
            /* Treat a counter reset/reinitialization as a new baseline. */
            binding->reported_count[source] = current;
            continue;
        }
        if (current == previous) {
            continue;
        }

        memset(&record, 0, sizeof(record));
        record.timestamp_us = estimator->sample_time_us;
        record.event_id = VP_EKF_LOG_EVENT_REJECTION_COUNT;
        record.type = VP_LOG_RECORD_CONTROL_DIAGNOSTIC;
        record.priority = VP_LOG_PRIORITY_INFO;
        record.payload_length = 9U;
        record.payload[0] = (uint8_t)source;
        write_u32_le(&record.payload[1], current);
        write_u32_le(&record.payload[5], current - previous);
        result = vp_logging_emit(logging, &record);
        if (result != VP_RESULT_OK) {
            return result;
        }
        binding->reported_count[source] = current;
    }
    return VP_RESULT_OK;
}
