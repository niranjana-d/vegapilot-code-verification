#include <assert.h>

#include "motion_sensor_health_binding.h"
#include "sensors.h"

static void test_imu_and_altitude_health_map_to_policy(void)
{
    vp_sensor_health_snapshot_t imu = {0};
    vp_sensor_health_snapshot_t barometer = {0};
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    imu.status = VP_SENSOR_HEALTH_HEALTHY;
    imu.has_sample = true;
    imu.last_valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    barometer.status = VP_SENSOR_HEALTH_DEGRADED;
    barometer.has_sample = true;
    barometer.last_valid_fields = VP_BAROMETER_HAS_ALTITUDE;

    assert(vp_motion_sensor_health_bind_snapshots(
               &imu, &barometer, &readiness, &failsafe_input) == VP_RESULT_OK);
    assert(readiness.imu_healthy);
    assert(readiness.altitude_valid);
    assert(failsafe_input.altitude_valid);
    assert(!readiness.estimator_valid);
    assert(!failsafe_input.estimator_valid);
    assert(!failsafe_input.critical_control_failure);
}

static void test_stale_or_incomplete_samples_fail_closed(void)
{
    vp_sensor_health_snapshot_t imu = {0};
    vp_sensor_health_snapshot_t barometer = {0};
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    imu.status = VP_SENSOR_HEALTH_STALE;
    imu.has_sample = true;
    imu.last_valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    barometer.status = VP_SENSOR_HEALTH_HEALTHY;
    barometer.has_sample = true;
    barometer.last_valid_fields = VP_BAROMETER_HAS_TEMPERATURE;
    failsafe_input.flight.safety_state = VP_VEHICLE_ARMED;

    assert(vp_motion_sensor_health_bind_snapshots(
               &imu, &barometer, &readiness, &failsafe_input) == VP_RESULT_OK);
    assert(!readiness.imu_healthy);
    assert(!readiness.altitude_valid);
    assert(!failsafe_input.altitude_valid);
    assert(failsafe_input.critical_control_failure);
}

static void test_invalid_snapshot_is_transactional(void)
{
    vp_sensor_health_snapshot_t imu = {0};
    vp_sensor_health_snapshot_t barometer = {0};
    vp_flight_readiness_t readiness = {0};
    vp_failsafe_input_t failsafe_input = {0};

    imu.status = (vp_sensor_health_status_t)99;
    barometer.status = VP_SENSOR_HEALTH_HEALTHY;
    readiness.imu_healthy = true;
    readiness.altitude_valid = true;
    failsafe_input.altitude_valid = true;

    assert(vp_motion_sensor_health_bind_snapshots(
               &imu, &barometer, &readiness, &failsafe_input) ==
           VP_RESULT_INVALID_ARGUMENT);
    assert(readiness.imu_healthy);
    assert(readiness.altitude_valid);
    assert(failsafe_input.altitude_valid);
}

int main(void)
{
    test_imu_and_altitude_health_map_to_policy();
    test_stale_or_incomplete_samples_fail_closed();
    test_invalid_snapshot_is_transactional();
    return 0;
}
