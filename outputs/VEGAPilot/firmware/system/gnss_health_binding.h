#ifndef VEGAPILOT_SYSTEM_GNSS_HEALTH_BINDING_H
#define VEGAPILOT_SYSTEM_GNSS_HEALTH_BINDING_H

#include "../failsafe/failsafe.h"
#include "../health/sensor_health.h"

/* Bind fresh GNSS position/fix field health into failsafe policy. */
vp_result_t vp_gnss_health_bind_snapshot(
    const vp_sensor_health_snapshot_t *snapshot,
    vp_failsafe_input_t *out_failsafe_input);

#endif /* VEGAPILOT_SYSTEM_GNSS_HEALTH_BINDING_H */
