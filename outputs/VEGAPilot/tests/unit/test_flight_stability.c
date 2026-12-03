#include <assert.h>
#include <math.h>
#include <string.h>

#include "flight_stability.h"

static vp_flight_stability_config_t make_config(void)
{
    const vp_flight_stability_config_t config = {
        100000U, 0.5f, 3.0f, 0.001f, 20000U, 50000U};
    return config;
}

static vp_ekf_output_t make_estimator(uint64_t sample_time_us,
                                     float roll_rad)
{
    vp_ekf_output_t estimator;
    memset(&estimator, 0, sizeof(estimator));
    estimator.health = VP_EKF_HEALTH_HEALTHY;
    estimator.sample_time_us = sample_time_us;
    estimator.nominal.attitude_body_to_ned.w = cosf(0.5f * roll_rad);
    estimator.nominal.attitude_body_to_ned.x = sinf(0.5f * roll_rad);
    return estimator;
}

static vp_imu_sample_t make_imu(uint64_t sample_time_us)
{
    vp_imu_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.timestamp_valid = true;
    sample.header.sample_time_us = sample_time_us;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    return sample;
}

static void test_sustained_tilt_and_recovery_hysteresis(void)
{
    vp_flight_stability_monitor_t monitor;
    vp_flight_stability_output_t output;
    vp_failsafe_input_t failsafe_input = {0};
    vp_ekf_output_t estimator;
    vp_imu_sample_t sample;
    const vp_flight_stability_config_t config = make_config();

    assert(vp_flight_stability_initialize(&config, &monitor) == VP_RESULT_OK);
    estimator = make_estimator(10000U, 0.8f);
    sample = make_imu(10000U);
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 10000U,
                                      &output) == VP_RESULT_OK);
    assert(!output.unstable);
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 15000U,
                                      &output) == VP_RESULT_DATA_INVALID);
    assert(!output.measurement_valid && !output.unstable);

    estimator.sample_time_us = 20000U;
    sample.header.sample_time_us = 20000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 20000U,
                                      &output) == VP_RESULT_OK);
    assert(!output.unstable);
    estimator.sample_time_us = 30000U;
    sample.header.sample_time_us = 30000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 30000U,
                                      &output) == VP_RESULT_OK);
    assert(output.unstable);
    assert(vp_flight_stability_apply_failsafe(&output, &failsafe_input) ==
           VP_RESULT_OK);
    assert(failsafe_input.critical_control_failure);

    estimator = make_estimator(40000U, 0.0f);
    sample.header.sample_time_us = 40000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 40000U,
                                      &output) == VP_RESULT_OK);
    assert(output.unstable);
    estimator.sample_time_us = 80000U;
    sample.header.sample_time_us = 80000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 80000U,
                                      &output) == VP_RESULT_OK);
    assert(output.unstable);
    estimator.sample_time_us = 90000U;
    sample.header.sample_time_us = 90000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 90000U,
                                      &output) == VP_RESULT_OK);
    assert(!output.unstable);
    /* Recovery never clears an already asserted centralized failsafe input. */
    assert(failsafe_input.critical_control_failure);

    estimator = make_estimator(100000U, 0.0f);
    sample = make_imu(100000U);
    sample.angular_rate_body_frd_rad_s.x = 4.0f;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 100000U,
                                      &output) == VP_RESULT_OK);
    estimator.sample_time_us = 120000U;
    sample.header.sample_time_us = 120000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 120000U,
                                      &output) == VP_RESULT_OK);
    assert(output.unstable);
}

static void test_stale_and_unhealthy_inputs_do_not_clear_instability(void)
{
    vp_flight_stability_monitor_t monitor;
    vp_flight_stability_output_t output;
    vp_failsafe_input_t failsafe_input = {0};
    vp_ekf_output_t estimator;
    vp_imu_sample_t sample;
    const vp_flight_stability_config_t config = make_config();

    assert(vp_flight_stability_initialize(&config, &monitor) == VP_RESULT_OK);
    estimator = make_estimator(10000U, 0.8f);
    sample = make_imu(10000U);
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 10000U,
                                      &output) == VP_RESULT_OK);
    estimator.sample_time_us = 30000U;
    sample.header.sample_time_us = 30000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 30000U,
                                      &output) == VP_RESULT_OK);
    assert(output.unstable);
    assert(vp_flight_stability_apply_failsafe(&output, &failsafe_input) ==
           VP_RESULT_OK);

    estimator.health = VP_EKF_HEALTH_DEGRADED;
    estimator.sample_time_us = 40000U;
    sample.header.sample_time_us = 40000U;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 40000U,
                                      &output) == VP_RESULT_NOT_READY);
    assert(!output.measurement_valid && output.unstable);
    assert(vp_flight_stability_apply_failsafe(&output, &failsafe_input) ==
           VP_RESULT_NOT_READY);
    assert(failsafe_input.critical_control_failure);

    estimator.health = VP_EKF_HEALTH_HEALTHY;
    assert(vp_flight_stability_update(&monitor, &estimator, &sample, 200000U,
                                      &output) == VP_RESULT_NOT_READY);
    assert(!output.measurement_valid && output.unstable);
}

int main(void)
{
    test_sustained_tilt_and_recovery_hysteresis();
    test_stale_and_unhealthy_inputs_do_not_clear_instability();
    return 0;
}
