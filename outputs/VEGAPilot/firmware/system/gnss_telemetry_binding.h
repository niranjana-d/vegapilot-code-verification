#ifndef VEGAPILOT_SYSTEM_GNSS_TELEMETRY_BINDING_H
#define VEGAPILOT_SYSTEM_GNSS_TELEMETRY_BINDING_H

#include "../communication/mavlink/mavlink_standard_telemetry.h"
#include "../interfaces/sensors.h"

/*
 * Map one validated GNSS sample into only the raw-GPS fields of a telemetry
 * snapshot. gps_time_usec must already use the caller's chosen MAVLink time
 * basis. Freshness remains the caller's responsibility.
 */
vp_result_t vp_gnss_telemetry_binding_map(
    const vp_gnss_sample_t *sample,
    uint64_t gps_time_usec,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot);

#endif
