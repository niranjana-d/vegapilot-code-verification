#include "mavlink_flight_status_binding.h"

#define VP_MAVLINK_ALLOWED_MODE_FLAGS \
    (VP_MAVLINK_BASE_MODE_AUTO_ENABLED | VP_MAVLINK_BASE_MODE_GUIDED_ENABLED | \
     VP_MAVLINK_BASE_MODE_STABILIZE_ENABLED | VP_MAVLINK_BASE_MODE_MANUAL_INPUT_ENABLED)

static vp_result_t config_validate(const vp_mavlink_flight_status_config_t *config)
{
    uint32_t i;
    uint32_t j;
    if (config == NULL) return VP_RESULT_INVALID_ARGUMENT;
    for (i = 0U; i < VP_FLIGHT_MODE_COUNT; ++i) {
        if ((config->mode_flags_by_flight_mode[i] & ~VP_MAVLINK_ALLOWED_MODE_FLAGS) != 0U)
            return VP_RESULT_DATA_INVALID;
        for (j = i + 1U; j < VP_FLIGHT_MODE_COUNT; ++j) {
            if (config->custom_mode_by_flight_mode[i] ==
                config->custom_mode_by_flight_mode[j]) return VP_RESULT_DATA_INVALID;
        }
    }
    return VP_RESULT_OK;
}

vp_result_t vp_mavlink_flight_status_apply(
    const vp_mavlink_flight_status_config_t *config,
    const vp_flight_mode_status_t *flight_status,
    const vp_failsafe_decision_t *failsafe_decision,
    vp_mavlink_telemetry_snapshot_t *in_out_snapshot)
{
    vp_mavlink_telemetry_snapshot_t candidate;
    vp_result_t result;
    uint8_t base_mode;
    uint8_t system_status;
    if (config == NULL || flight_status == NULL || failsafe_decision == NULL ||
        in_out_snapshot == NULL) return VP_RESULT_INVALID_ARGUMENT;
    result = config_validate(config);
    if (result != VP_RESULT_OK) return result;
    if ((int32_t)flight_status->flight_mode < 0 ||
        flight_status->flight_mode >= VP_FLIGHT_MODE_COUNT ||
        (flight_status->safety_state != VP_VEHICLE_DISARMED &&
         flight_status->safety_state != VP_VEHICLE_ARMED) ||
        (int32_t)failsafe_decision->action < (int32_t)VP_FAILSAFE_ACTION_CONTINUE ||
        failsafe_decision->action > VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE)
        return VP_RESULT_DATA_INVALID;

    base_mode = (uint8_t)(VP_MAVLINK_BASE_MODE_CUSTOM_MODE_ENABLED |
        config->mode_flags_by_flight_mode[flight_status->flight_mode]);
    if (flight_status->safety_state == VP_VEHICLE_ARMED)
        base_mode |= VP_MAVLINK_BASE_MODE_SAFETY_ARMED;
    if (failsafe_decision->action == VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE)
        system_status = VP_MAVLINK_STATE_EMERGENCY;
    else if (flight_status->mode_exit_required || failsafe_decision->critical_latched ||
             (failsafe_decision->action != VP_FAILSAFE_ACTION_CONTINUE &&
              failsafe_decision->action != VP_FAILSAFE_ACTION_REPORT_WARNING))
        system_status = VP_MAVLINK_STATE_CRITICAL;
    else if (flight_status->safety_state == VP_VEHICLE_ARMED)
        system_status = VP_MAVLINK_STATE_ACTIVE;
    else
        system_status = VP_MAVLINK_STATE_STANDBY;

    candidate = *in_out_snapshot;
    candidate.heartbeat_valid = true;
    candidate.custom_mode = config->custom_mode_by_flight_mode[flight_status->flight_mode];
    candidate.vehicle_type = config->vehicle_type;
    candidate.autopilot_type = config->autopilot_type;
    candidate.base_mode = base_mode;
    candidate.system_status = system_status;
    *in_out_snapshot = candidate;
    return VP_RESULT_OK;
}
