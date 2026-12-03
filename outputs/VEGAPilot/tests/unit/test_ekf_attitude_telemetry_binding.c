#include <assert.h>
#include <math.h>
#include <string.h>

#include "ekf_attitude_telemetry_binding.h"

static void test_maps_attitude_and_bias_corrected_rates(void)
{
    vp_ekf_output_t estimator;
    vp_imu_sample_t imu;
    vp_flight_readiness_t readiness;
    vp_mavlink_telemetry_snapshot_t snapshot;
    memset(&estimator, 0, sizeof(estimator));
    memset(&imu, 0, sizeof(imu));
    memset(&readiness, 0, sizeof(readiness));
    memset(&snapshot, 0, sizeof(snapshot));
    estimator.health = VP_EKF_HEALTH_HEALTHY;
    readiness.estimator_valid = true;
    readiness.attitude_valid = true;
    estimator.sample_time_us = 1234567U;
    estimator.nominal.attitude_body_to_ned =
        (vp_quatf_t){0.70710678f, 0.0f, 0.0f, 0.70710678f};
    estimator.nominal.gyro_bias_body_rad_s = (vp_vec3f_t){0.1f, -0.2f, 0.3f};
    imu.header.timestamp_valid = true;
    imu.header.sample_time_us = estimator.sample_time_us;
    imu.valid_fields = VP_IMU_HAS_GYRO;
    imu.angular_rate_body_frd_rad_s = (vp_vec3f_t){0.5f, 0.4f, -0.1f};
    snapshot.heartbeat_valid = true;

    assert(vp_ekf_attitude_telemetry_binding_map(&estimator, &imu, &readiness, 1234U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.heartbeat_valid && snapshot.attitude_valid);
    assert(snapshot.time_boot_ms == 1234U);
    assert(fabsf(snapshot.roll_rad) < 1.0e-5f);
    assert(fabsf(snapshot.pitch_rad) < 1.0e-5f);
    assert(fabsf(snapshot.yaw_rad - 1.5707963f) < 1.0e-5f);
    assert(fabsf(snapshot.rollspeed_rad_s - 0.4f) < 1.0e-5f);
    assert(fabsf(snapshot.pitchspeed_rad_s - 0.6f) < 1.0e-5f);
    assert(fabsf(snapshot.yawspeed_rad_s + 0.4f) < 1.0e-5f);
}

static void test_rejects_mismatched_epoch_without_mutation(void)
{
    vp_ekf_output_t estimator;
    vp_imu_sample_t imu;
    vp_flight_readiness_t readiness;
    vp_mavlink_telemetry_snapshot_t snapshot;
    vp_mavlink_telemetry_snapshot_t before;
    memset(&estimator, 0, sizeof(estimator));
    memset(&imu, 0, sizeof(imu));
    memset(&readiness, 0, sizeof(readiness));
    memset(&snapshot, 0x6b, sizeof(snapshot));
    before = snapshot;
    estimator.health = VP_EKF_HEALTH_HEALTHY;
    readiness.estimator_valid = true;
    readiness.attitude_valid = true;
    estimator.sample_time_us = 50U;
    imu.header.timestamp_valid = true;
    imu.header.sample_time_us = 49U;
    imu.valid_fields = VP_IMU_HAS_GYRO;
    assert(vp_ekf_attitude_telemetry_binding_map(&estimator, &imu, &readiness, 10U, &snapshot) == VP_RESULT_NOT_READY);
    assert(memcmp(&snapshot, &before, sizeof(snapshot)) == 0);

    imu.header.sample_time_us = estimator.sample_time_us;
    readiness.attitude_valid = false;
    assert(vp_ekf_attitude_telemetry_binding_map(&estimator, &imu, &readiness, 10U, &snapshot) == VP_RESULT_NOT_READY);
    assert(memcmp(&snapshot, &before, sizeof(snapshot)) == 0);
}

int main(void)
{
    test_maps_attitude_and_bias_corrected_rates();
    test_rejects_mismatched_epoch_without_mutation();
    return 0;
}
