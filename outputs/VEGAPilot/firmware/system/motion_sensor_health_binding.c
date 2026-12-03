#include "motion_sensor_health_binding.h"

#include "../interfaces/sensors.h"

static bool snapshot_has_fields(
    const vp_sensor_health_snapshot_t *snapshot,
    const uint32_t required_fields)
{
    return snapshot->has_sample &&
        (snapshot->status == VP_SENSOR_HEALTH_HEALTHY ||
         snapshot->status == VP_SENSOR_HEALTH_DEGRADED) &&
        (snapshot->last_valid_fields & required_fields) == required_fields;
}

static bool status_is_valid(const vp_sensor_health_snapshot_t *snapshot)
{
    return (int32_t)snapshot->status >= (int32_t)VP_SENSOR_HEALTH_UNKNOWN &&
        snapshot->status <= VP_SENSOR_HEALTH_FAULT;
}

vp_result_t vp_motion_sensor_health_bind_snapshots(
    const vp_sensor_health_snapshot_t *imu_snapshot,
    const vp_sensor_health_snapshot_t *barometer_snapshot,
    vp_flight_readiness_t *out_readiness,
    vp_failsafe_input_t *out_failsafe_input)
{
    const uint32_t imu_required_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    const uint32_t altitude_required_fields = VP_BAROMETER_HAS_ALTITUDE;
    bool imu_healthy;
    bool altitude_valid;

    if (imu_snapshot == 0 || barometer_snapshot == 0 ||
        out_readiness == 0 || out_failsafe_input == 0 ||
        !status_is_valid(imu_snapshot) || !status_is_valid(barometer_snapshot)) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    imu_healthy = snapshot_has_fields(imu_snapshot, imu_required_fields);
    altitude_valid = snapshot_has_fields(barometer_snapshot,
                                          altitude_required_fields);
    out_readiness->imu_healthy = imu_healthy;
    out_readiness->altitude_valid = altitude_valid;
    out_failsafe_input->altitude_valid = altitude_valid;
    if (!imu_healthy &&
        out_failsafe_input->flight.safety_state == VP_VEHICLE_ARMED) {
        out_failsafe_input->critical_control_failure = true;
    }
    return VP_RESULT_OK;
}
