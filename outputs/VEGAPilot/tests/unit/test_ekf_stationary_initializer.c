#include <assert.h>
#include <math.h>
#include <string.h>

#include "ekf_stationary_initializer.h"
#include "math_utils.h"

static vp_ekf_stationary_initializer_config_t make_config(void)
{
    vp_ekf_stationary_initializer_config_t config;
    uint32_t i;
    memset(&config, 0, sizeof(config));
    config.minimum_samples = 3U;
    config.maximum_window_us = 50000U;
    config.maximum_sample_interval_us = 15000U;
    config.gravity_m_s2 = 9.80665f;
    config.maximum_specific_force_error_m_s2 = 0.5f;
    config.maximum_gyro_rate_rad_s = 0.2f;
    config.maximum_gyro_variance = 0.001f;
    config.maximum_accel_variance = 0.01f;
    config.minimum_quaternion_norm = 0.001f;
    config.initial_yaw_rad = 0.7f;
    config.minimum_yaw_variance_rad2 = 4.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        config.initial_covariance_diagonal[i] = 1.0f;
    }
    config.initial_covariance_diagonal[8] = 4.0f;
    return config;
}

static vp_imu_sample_t stationary_sample(vp_time_us_t time_us)
{
    vp_imu_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = time_us;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sample.angular_rate_body_frd_rad_s = (vp_vec3f_t){0.01f, -0.02f, 0.03f};
    sample.acceleration_body_frd_m_s2.z = -9.80665f;
    return sample;
}

static void test_stationary_window_emits_uncertain_yaw_seed(void)
{
    vp_ekf_stationary_initializer_t initializer;
    vp_ekf_stationary_initializer_output_t output;
    const vp_ekf_stationary_initializer_config_t config = make_config();
    vp_imu_sample_t sample;
    assert(vp_ekf_stationary_initializer_init(&initializer, &config) ==
           VP_RESULT_OK);
    sample = stationary_sample(0U);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_NOT_READY);
    sample = stationary_sample(10000U);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_NOT_READY);
    sample = stationary_sample(20000U);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_OK);
    assert(output.initial_time_us == 20000U);
    assert(fabsf(output.initial_nominal.velocity_ned_m_s.x) < 0.0001f);
    assert(fabsf(output.initial_nominal.gyro_bias_body_rad_s.z - 0.03f) <
           0.0001f);
    assert(fabsf(output.initial_nominal.accel_bias_body_m_s2.z) < 0.0001f);
    assert(fabsf(output.initial_nominal.attitude_body_to_ned.w -
                 cosf(0.35f)) < 0.0001f);
    assert(fabsf(output.initial_nominal.attitude_body_to_ned.z -
                 sinf(0.35f)) < 0.0001f);
    assert(output.initial_covariance_diagonal[8] >=
           config.minimum_yaw_variance_rad2);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_NOT_READY);
}

static void test_motion_and_bad_samples_discard_window(void)
{
    vp_ekf_stationary_initializer_t initializer;
    vp_ekf_stationary_initializer_output_t output;
    const vp_ekf_stationary_initializer_config_t config = make_config();
    vp_imu_sample_t sample = stationary_sample(1000U);
    assert(vp_ekf_stationary_initializer_init(&initializer, &config) ==
           VP_RESULT_OK);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_NOT_READY);
    assert(initializer.sample_count == 1U);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, false, &output) == VP_RESULT_NOT_READY);
    assert(initializer.sample_count == 0U);
    sample = stationary_sample(2000U);
    sample.acceleration_body_frd_m_s2.z = 0.0f;
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_DATA_INVALID);
    assert(initializer.sample_count == 0U);
}

static void test_tilt_seed_aligns_specific_force_with_ned_up(void)
{
    vp_ekf_stationary_initializer_t initializer;
    vp_ekf_stationary_initializer_output_t output;
    const vp_ekf_stationary_initializer_config_t config = make_config();
    vp_imu_sample_t sample;
    vp_vec3f_t rotated;
    uint32_t i;
    assert(vp_ekf_stationary_initializer_init(&initializer, &config) ==
           VP_RESULT_OK);
    for (i = 0U; i < config.minimum_samples; i++) {
        sample = stationary_sample(i * 10000U);
        sample.acceleration_body_frd_m_s2.y = -9.80665f * sinf(0.2f);
        sample.acceleration_body_frd_m_s2.z = -9.80665f * cosf(0.2f);
        if (i + 1U < config.minimum_samples) {
            assert(vp_ekf_stationary_initializer_add_sample(
                       &initializer, &sample, true, &output) ==
                   VP_RESULT_NOT_READY);
        } else {
            assert(vp_ekf_stationary_initializer_add_sample(
                       &initializer, &sample, true, &output) == VP_RESULT_OK);
        }
    }
    assert(vp_quatf_rotate_vector(
               output.initial_nominal.attitude_body_to_ned,
               sample.acceleration_body_frd_m_s2, &rotated) == VP_RESULT_OK);
    assert(fabsf(rotated.x) < 0.0001f);
    assert(fabsf(rotated.y) < 0.0001f);
    assert(fabsf(rotated.z + 9.80665f) < 0.0001f);
}

static void test_timestamp_gap_restarts_window(void)
{
    vp_ekf_stationary_initializer_t initializer;
    vp_ekf_stationary_initializer_output_t output;
    const vp_ekf_stationary_initializer_config_t config = make_config();
    vp_imu_sample_t sample = stationary_sample(1000U);
    assert(vp_ekf_stationary_initializer_init(&initializer, &config) ==
           VP_RESULT_OK);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_NOT_READY);
    sample = stationary_sample(20000U);
    assert(vp_ekf_stationary_initializer_add_sample(
               &initializer, &sample, true, &output) == VP_RESULT_NOT_READY);
    assert(initializer.sample_count == 0U);
}

static void test_yaw_covariance_must_remain_uncertain(void)
{
    vp_ekf_stationary_initializer_t initializer;
    vp_ekf_stationary_initializer_config_t config = make_config();
    config.initial_covariance_diagonal[8] = 0.1f;
    assert(vp_ekf_stationary_initializer_init(&initializer, &config) ==
           VP_RESULT_DATA_INVALID);
}

int main(void)
{
    test_stationary_window_emits_uncertain_yaw_seed();
    test_motion_and_bad_samples_discard_window();
    test_tilt_seed_aligns_specific_force_with_ned_up();
    test_timestamp_gap_restarts_window();
    test_yaw_covariance_must_remain_uncertain();
    return 0;
}
