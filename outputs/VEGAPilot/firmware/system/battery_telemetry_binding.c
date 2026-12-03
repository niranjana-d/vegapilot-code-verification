#include "battery_telemetry_binding.h"

#include <math.h>
#include <string.h>

static vp_result_t round_to_i32(float value, int32_t *out_value)
{
    const double rounded = floor((double)value + 0.5);
    if (!isfinite(value) || value < 0.0f ||
        rounded > (double)INT32_MAX) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_value = (int32_t)rounded;
    return VP_RESULT_OK;
}

static vp_result_t amps_to_centiamp(float value, int16_t *out_value)
{
    const double scaled = (double)value * 100.0;
    const double rounded = floor(scaled + 0.5);
    if (!isfinite(value) || value < 0.0f || rounded > (double)INT16_MAX) {
        return VP_RESULT_DATA_INVALID;
    }
    *out_value = (int16_t)rounded;
    return VP_RESULT_OK;
}

vp_result_t vp_battery_telemetry_binding_map(
    const vp_battery_health_snapshot_t *health_snapshot,
    const vp_battery_telemetry_fields_t *additional_fields,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot)
{
    const uint32_t known_battery_fields = VP_BATTERY_HAS_VOLTAGE |
        VP_BATTERY_HAS_CURRENT | VP_BATTERY_HAS_CONSUMED_MAH |
        VP_BATTERY_HAS_STATE;
    vp_mavlink_telemetry_snapshot_t candidate;
    int32_t consumed_mah = -1;
    int16_t current_ca = -1;
    uint16_t cell_index;
    vp_result_t result;

    if (health_snapshot == 0 || additional_fields == 0 ||
        in_out_snapshot == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    candidate = *in_out_snapshot;
    candidate.battery_valid = false;
    if (!health_snapshot->battery_valid || !health_snapshot->battery_fresh ||
        health_snapshot->status != VP_BATTERY_HEALTH_HEALTHY ||
        !health_snapshot->has_sample ||
        (health_snapshot->valid_fields & VP_BATTERY_HAS_VOLTAGE) == 0U) {
        *in_out_snapshot = candidate;
        return VP_RESULT_NOT_READY;
    }
    if ((health_snapshot->valid_fields & ~known_battery_fields) != 0U ||
        !health_snapshot->sample.timestamp_valid ||
        health_snapshot->sample.valid_fields != health_snapshot->valid_fields ||
        !isfinite(health_snapshot->sample.voltage_v) ||
        health_snapshot->sample.voltage_v <= 0.0f ||
        additional_fields->cell_count > 10U ||
        additional_fields->energy_consumed_hj < -1 ||
        additional_fields->remaining_percent < -1 ||
        additional_fields->remaining_percent > 100) {
        *in_out_snapshot = candidate;
        return VP_RESULT_DATA_INVALID;
    }
    if ((health_snapshot->valid_fields & VP_BATTERY_HAS_CONSUMED_MAH) != 0U) {
        result = round_to_i32(health_snapshot->sample.consumed_mah,
                              &consumed_mah);
        if (result != VP_RESULT_OK) {
            *in_out_snapshot = candidate;
            return result;
        }
    }
    if ((health_snapshot->valid_fields & VP_BATTERY_HAS_CURRENT) != 0U) {
        result = amps_to_centiamp(health_snapshot->sample.current_a,
                                  &current_ca);
        if (result != VP_RESULT_OK) {
            *in_out_snapshot = candidate;
            return result;
        }
    }

    candidate.battery_consumed_mah = consumed_mah;
    candidate.battery_energy_consumed_hj = additional_fields->energy_consumed_hj;
    candidate.battery_temperature_cdegc = additional_fields->temperature_cdegc;
    candidate.battery_cell_count = additional_fields->cell_count;
    for (cell_index = 0U; cell_index < 10U; ++cell_index) {
        candidate.battery_cell_voltage_mv[cell_index] =
            cell_index < additional_fields->cell_count
                ? additional_fields->cell_voltage_mv[cell_index]
                : UINT16_MAX;
    }
    candidate.battery_current_ca = current_ca;
    candidate.battery_id = additional_fields->battery_id;
    candidate.battery_function = additional_fields->battery_function;
    candidate.battery_type = additional_fields->battery_type;
    candidate.battery_remaining_percent = additional_fields->remaining_percent;
    candidate.battery_valid = true;
    *in_out_snapshot = candidate;
    return VP_RESULT_OK;
}
