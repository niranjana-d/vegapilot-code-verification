#ifndef VEGAPILOT_SYSTEM_MAVLINK_FLIGHT_STATUS_BINDING_H
#define VEGAPILOT_SYSTEM_MAVLINK_FLIGHT_STATUS_BINDING_H

#include "../communication/mavlink/mavlink_standard_telemetry.h"
#include "../failsafe/failsafe.h"

#define VP_MAVLINK_BASE_MODE_CUSTOM_MODE_ENABLED 1U
#define VP_MAVLINK_BASE_MODE_AUTO_ENABLED 4U
#define VP_MAVLINK_BASE_MODE_GUIDED_ENABLED 8U
#define VP_MAVLINK_BASE_MODE_STABILIZE_ENABLED 16U
#define VP_MAVLINK_BASE_MODE_MANUAL_INPUT_ENABLED 64U
#define VP_MAVLINK_BASE_MODE_SAFETY_ARMED 128U

#define VP_MAVLINK_STATE_STANDBY 3U
#define VP_MAVLINK_STATE_ACTIVE 4U
#define VP_MAVLINK_STATE_CRITICAL 5U
#define VP_MAVLINK_STATE_EMERGENCY 6U

typedef struct {
    uint8_t vehicle_type;
    uint8_t autopilot_type;
    uint32_t custom_mode_by_flight_mode[VP_FLIGHT_MODE_COUNT];
    /* Integrator-selected MAVLink mode flags per VEGAPilot flight mode. */
    uint8_t mode_flags_by_flight_mode[VP_FLIGHT_MODE_COUNT];
} vp_mavlink_flight_status_config_t;

/* Update only HEARTBEAT fields in the telemetry snapshot after validating the
 * configured mode map and current policy/failsafe snapshots. */
vp_result_t vp_mavlink_flight_status_apply(
    const vp_mavlink_flight_status_config_t *config,
    const vp_flight_mode_status_t *flight_status,
    const vp_failsafe_decision_t *failsafe_decision,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot);

#endif
