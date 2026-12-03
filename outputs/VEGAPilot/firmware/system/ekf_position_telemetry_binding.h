#ifndef VEGAPILOT_SYSTEM_EKF_POSITION_TELEMETRY_BINDING_H
#define VEGAPILOT_SYSTEM_EKF_POSITION_TELEMETRY_BINDING_H

#include "../communication/mavlink/mavlink_standard_telemetry.h"
#include "../estimation/state_estimator/ekf.h"
#include "../flight_modes/flight_modes.h"
#include "../navigation/navigation.h"

/* Maps a health-qualified local-NED EKF state to GLOBAL_POSITION_INT fields. */
vp_result_t vp_ekf_position_telemetry_binding_map(
    const vp_ekf_output_t *estimator,
    const vp_navigation_t *navigation,
    const vp_flight_readiness_t *readiness,
    uint32_t time_boot_ms,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot);

#endif
