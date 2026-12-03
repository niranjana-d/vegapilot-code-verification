#ifndef VEGAPILOT_SYSTEM_MOTION_SENSOR_HEALTH_BINDING_H
#define VEGAPILOT_SYSTEM_MOTION_SENSOR_HEALTH_BINDING_H

#include "../failsafe/failsafe.h"
#include "../health/sensor_health.h"

/* Bind required IMU and altitude sample health into readiness/failsafe state. */
vp_result_t vp_motion_sensor_health_bind_snapshots(
    const vp_sensor_health_snapshot_t *imu_snapshot,
    const vp_sensor_health_snapshot_t *barometer_snapshot,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input);

#endif /* VEGAPILOT_SYSTEM_MOTION_SENSOR_HEALTH_BINDING_H */
