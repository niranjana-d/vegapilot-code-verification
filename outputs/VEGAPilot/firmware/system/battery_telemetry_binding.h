#ifndef VEGAPILOT_SYSTEM_BATTERY_TELEMETRY_BINDING_H
#define VEGAPILOT_SYSTEM_BATTERY_TELEMETRY_BINDING_H

#include "../communication/mavlink/mavlink_standard_telemetry.h"
#include "../health/battery_health.h"

/* Battery fields not present in the pack-level sample remain caller-owned. */
typedef struct {
    int32_t energy_consumed_hj; /* -1 means unknown per MAVLink. */
    int16_t temperature_cdegc;  /* INT16_MAX means unknown. */
    uint8_t cell_count;
    uint16_t cell_voltage_mv[10];
    uint8_t battery_id;
    uint8_t battery_function;
    uint8_t battery_type;
    int8_t remaining_percent; /* -1 means unknown. */
} vp_battery_telemetry_fields_t;

/* Maps one healthy/fresh battery snapshot; invalid input clears battery_valid. */
vp_result_t vp_battery_telemetry_binding_map(
    const vp_battery_health_snapshot_t *health_snapshot,
    const vp_battery_telemetry_fields_t *additional_fields,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot);

#endif
