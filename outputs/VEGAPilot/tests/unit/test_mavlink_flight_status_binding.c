#include "mavlink_flight_status_binding.h"

#include <assert.h>
#include <string.h>

int main(void)
{
    vp_mavlink_flight_status_config_t config;
    vp_flight_mode_status_t flight;
    vp_failsafe_decision_t failsafe;
    vp_mavlink_telemetry_snapshot_t snapshot, before;
    uint32_t i;
    memset(&config, 0, sizeof(config));
    for (i = 0U; i < VP_FLIGHT_MODE_COUNT; ++i)
        config.custom_mode_by_flight_mode[i] = 10U + i;
    config.vehicle_type = 2U; config.autopilot_type = 3U;
    config.mode_flags_by_flight_mode[VP_FLIGHT_MODE_STABILIZE] =
        VP_MAVLINK_BASE_MODE_STABILIZE_ENABLED | VP_MAVLINK_BASE_MODE_MANUAL_INPUT_ENABLED;
    config.mode_flags_by_flight_mode[VP_FLIGHT_MODE_AUTO_MISSION] =
        VP_MAVLINK_BASE_MODE_AUTO_ENABLED | VP_MAVLINK_BASE_MODE_GUIDED_ENABLED;
    memset(&flight, 0, sizeof(flight));
    flight.safety_state = VP_VEHICLE_DISARMED;
    flight.flight_mode = VP_FLIGHT_MODE_STABILIZE;
    memset(&failsafe, 0, sizeof(failsafe));
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.roll_rad = 2.5f;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);
    assert(snapshot.heartbeat_valid && snapshot.custom_mode == 10U &&
           snapshot.system_status == VP_MAVLINK_STATE_STANDBY &&
           snapshot.roll_rad == 2.5f &&
           (snapshot.base_mode & VP_MAVLINK_BASE_MODE_SAFETY_ARMED) == 0U);

    flight.safety_state = VP_VEHICLE_ARMED;
    flight.flight_mode = VP_FLIGHT_MODE_AUTO_MISSION;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);
    assert(snapshot.custom_mode == 13U && snapshot.system_status == VP_MAVLINK_STATE_ACTIVE &&
           (snapshot.base_mode & VP_MAVLINK_BASE_MODE_SAFETY_ARMED) != 0U);

    flight.mode_exit_required = true;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);
    assert(snapshot.system_status == VP_MAVLINK_STATE_CRITICAL);
    flight.mode_exit_required = false;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);

    failsafe.action = VP_FAILSAFE_ACTION_REQUEST_MODE;
    failsafe.target_mode = VP_FLIGHT_MODE_RTL;
    failsafe.has_target_mode = true;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);
    assert(snapshot.system_status == VP_MAVLINK_STATE_CRITICAL);

    failsafe.critical_latched = true;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);
    assert(snapshot.system_status == VP_MAVLINK_STATE_CRITICAL);
    failsafe.action = VP_FAILSAFE_ACTION_NO_SAFE_GUIDANCE;
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_OK);
    assert(snapshot.system_status == VP_MAVLINK_STATE_EMERGENCY);

    before = snapshot;
    config.custom_mode_by_flight_mode[1] = config.custom_mode_by_flight_mode[0];
    assert(vp_mavlink_flight_status_apply(&config, &flight, &failsafe,
                                          &snapshot) == VP_RESULT_DATA_INVALID);
    assert(memcmp(&snapshot, &before, sizeof(snapshot)) == 0);
    return 0;
}
