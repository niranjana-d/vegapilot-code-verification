#ifndef VEGAPILOT_SYSTEM_BATTERY_HEALTH_BINDING_H
#define VEGAPILOT_SYSTEM_BATTERY_HEALTH_BINDING_H

#include "../failsafe/failsafe.h"
#include "../health/battery_health.h"

/* Map one health snapshot into arm readiness and failsafe battery status. */
vp_result_t vp_battery_health_bind_snapshot(
    const vp_battery_health_snapshot_t *snapshot,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input);

#endif /* VEGAPILOT_SYSTEM_BATTERY_HEALTH_BINDING_H */
