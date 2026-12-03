#include "battery_health_binding.h"

vp_result_t vp_battery_health_bind_snapshot(
    const vp_battery_health_snapshot_t *snapshot,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input)
{
    if (snapshot == 0 || out_readiness == 0 || out_failsafe_input == 0)
        return VP_RESULT_INVALID_ARGUMENT;

    out_readiness->battery_valid = snapshot->battery_valid;
    if (!snapshot->battery_valid) {
        out_failsafe_input->battery_state = VP_FAILSAFE_BATTERY_UNKNOWN;
        return VP_RESULT_OK;
    }

    switch (snapshot->battery_state) {
    case VP_BATTERY_STATE_NORMAL:
        out_failsafe_input->battery_state = VP_FAILSAFE_BATTERY_VALID;
        break;
    case VP_BATTERY_STATE_LOW:
        out_failsafe_input->battery_state = VP_FAILSAFE_BATTERY_WARNING;
        break;
    case VP_BATTERY_STATE_CRITICAL:
        out_failsafe_input->battery_state = VP_FAILSAFE_BATTERY_CRITICAL;
        break;
    case VP_BATTERY_STATE_UNKNOWN:
    default:
        out_readiness->battery_valid = false;
        out_failsafe_input->battery_state = VP_FAILSAFE_BATTERY_UNKNOWN;
        break;
    }
    return VP_RESULT_OK;
}
