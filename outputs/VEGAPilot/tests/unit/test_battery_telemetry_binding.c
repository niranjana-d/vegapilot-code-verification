#include <assert.h>
#include <limits.h>
#include <string.h>

#include "battery_telemetry_binding.h"

static void test_maps_valid_pack_snapshot_and_caller_fields(void)
{
    vp_battery_health_snapshot_t health;
    vp_battery_telemetry_fields_t fields;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&health, 0, sizeof(health));
    memset(&fields, 0, sizeof(fields));
    memset(&snapshot, 0, sizeof(snapshot));
    health.status = VP_BATTERY_HEALTH_HEALTHY;
    health.has_sample = true;
    health.battery_valid = true;
    health.battery_fresh = true;
    health.valid_fields = VP_BATTERY_HAS_VOLTAGE | VP_BATTERY_HAS_CURRENT |
                          VP_BATTERY_HAS_CONSUMED_MAH;
    health.sample.timestamp_valid = true;
    health.sample.valid_fields = health.valid_fields;
    health.sample.voltage_v = 14.8f;
    health.sample.current_a = 12.34f;
    health.sample.consumed_mah = 456.7f;
    fields.energy_consumed_hj = -1;
    fields.temperature_cdegc = INT16_MAX;
    fields.cell_count = 2U;
    fields.cell_voltage_mv[0] = 4100U;
    fields.cell_voltage_mv[1] = 4050U;
    fields.remaining_percent = -1;

    assert(vp_battery_telemetry_binding_map(&health, &fields, &snapshot) == VP_RESULT_OK);
    assert(snapshot.battery_valid);
    assert(snapshot.battery_consumed_mah == 457);
    assert(snapshot.battery_energy_consumed_hj == -1);
    assert(snapshot.battery_temperature_cdegc == INT16_MAX);
    assert(snapshot.battery_current_ca == 1234);
    assert(snapshot.battery_cell_count == 2U);
    assert(snapshot.battery_cell_voltage_mv[0] == 4100U);
    assert(snapshot.battery_cell_voltage_mv[1] == 4050U);
    assert(snapshot.battery_cell_voltage_mv[2] == UINT16_MAX);
    assert(snapshot.battery_remaining_percent == -1);
}

static void test_stale_input_clears_validity(void)
{
    vp_battery_health_snapshot_t health;
    vp_battery_telemetry_fields_t fields;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&health, 0, sizeof(health));
    memset(&fields, 0, sizeof(fields));
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.battery_valid = true;
    health.status = VP_BATTERY_HEALTH_STALE;
    assert(vp_battery_telemetry_binding_map(&health, &fields, &snapshot) == VP_RESULT_NOT_READY);
    assert(!snapshot.battery_valid);
}

static void test_missing_optional_pack_fields_use_unknown_values(void)
{
    vp_battery_health_snapshot_t health;
    vp_battery_telemetry_fields_t fields;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&health, 0, sizeof(health));
    memset(&fields, 0, sizeof(fields));
    memset(&snapshot, 0, sizeof(snapshot));
    health.status = VP_BATTERY_HEALTH_HEALTHY;
    health.has_sample = true;
    health.battery_valid = true;
    health.battery_fresh = true;
    health.valid_fields = VP_BATTERY_HAS_VOLTAGE;
    health.sample.timestamp_valid = true;
    health.sample.valid_fields = VP_BATTERY_HAS_VOLTAGE;
    health.sample.voltage_v = 11.1f;
    fields.energy_consumed_hj = -1;
    fields.temperature_cdegc = INT16_MAX;
    fields.remaining_percent = -1;

    assert(vp_battery_telemetry_binding_map(&health, &fields, &snapshot) == VP_RESULT_OK);
    assert(snapshot.battery_valid);
    assert(snapshot.battery_consumed_mah == -1);
    assert(snapshot.battery_current_ca == -1);
    assert(snapshot.battery_cell_count == 0U);
    assert(snapshot.battery_cell_voltage_mv[0] == UINT16_MAX);
    assert(snapshot.battery_energy_consumed_hj == -1);
    assert(snapshot.battery_remaining_percent == -1);
}

static void test_rejects_out_of_range_current_and_clears_validity(void)
{
    vp_battery_health_snapshot_t health;
    vp_battery_telemetry_fields_t fields;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&health, 0, sizeof(health));
    memset(&fields, 0, sizeof(fields));
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.battery_valid = true;
    health.status = VP_BATTERY_HEALTH_HEALTHY;
    health.has_sample = true;
    health.battery_valid = true;
    health.battery_fresh = true;
    health.valid_fields = VP_BATTERY_HAS_VOLTAGE | VP_BATTERY_HAS_CURRENT;
    health.sample.timestamp_valid = true;
    health.sample.valid_fields = health.valid_fields;
    health.sample.voltage_v = 14.8f;
    health.sample.current_a = 400.0f;
    fields.energy_consumed_hj = -1;
    fields.temperature_cdegc = INT16_MAX;
    fields.remaining_percent = -1;
    assert(vp_battery_telemetry_binding_map(&health, &fields, &snapshot) == VP_RESULT_DATA_INVALID);
    assert(!snapshot.battery_valid);
}

int main(void)
{
    test_maps_valid_pack_snapshot_and_caller_fields();
    test_stale_input_clears_validity();
    test_missing_optional_pack_fields_use_unknown_values();
    test_rejects_out_of_range_current_and_clears_validity();
    return 0;
}
