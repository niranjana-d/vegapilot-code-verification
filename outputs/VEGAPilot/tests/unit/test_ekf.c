#include <assert.h>
#include <math.h>
#include <string.h>

#include "ekf.h"

static vp_ekf_config_t make_config(void)
{
    vp_ekf_config_t config;
    uint32_t i;
    memset(&config, 0, sizeof(config));
    config.gravity_m_s2 = 9.80665f;
    config.maximum_imu_dt_us = 20000U;
    config.gyro_noise_variance = 0.001f;
    config.accel_noise_variance = 0.01f;
    config.gyro_bias_walk_variance = 0.00001f;
    config.accel_bias_walk_variance = 0.0001f;
    config.minimum_quaternion_norm = 0.001f;
    config.maximum_covariance_asymmetry = 0.01f;
    config.maximum_imu_angular_rate_rad_s = 1000000.0f;
    config.maximum_imu_specific_force_m_s2 = 1000000.0f;
    config.maximum_gnss_position_innovation_squared = 25.0f;
    config.maximum_gnss_velocity_innovation_squared = 25.0f;
    config.maximum_baro_altitude_innovation_squared = 25.0f;
    config.maximum_stationary_velocity_innovation_squared = 25.0f;
    config.maximum_compass_yaw_innovation_squared = 25.0f;
    config.maximum_position_norm_m = 1000000.0f;
    config.maximum_velocity_norm_m_s = 10000.0f;
    config.maximum_gyro_bias_norm_rad_s = 1000.0f;
    config.maximum_accel_bias_norm_m_s2 = 10000.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        config.maximum_covariance_diagonal[i] = 1000.0f;
    }
    return config;
}

static vp_ekf_nominal_state_t make_initial_state(void)
{
    vp_ekf_nominal_state_t state;
    memset(&state, 0, sizeof(state));
    state.attitude_body_to_ned.w = 1.0f;
    return state;
}

static void initialize(vp_ekf_t *ekf)
{
    const vp_ekf_config_t config = make_config();
    const vp_ekf_nominal_state_t initial = make_initial_state();
    float covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        covariance[i] = 1.0f;
    }
    assert(vp_ekf_initialize(&config, &initial, covariance, 0U, ekf) ==
           VP_RESULT_OK);
}

static vp_imu_sample_t stationary_sample(vp_time_us_t time_us)
{
    vp_imu_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = time_us;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sample.acceleration_body_frd_m_s2.z = -9.80665f;
    return sample;
}

static void test_stationary_prediction_and_covariance_output(void)
{
    vp_ekf_t ekf;
    vp_ekf_output_t output;
    vp_imu_sample_t sample;
    initialize(&ekf);
    sample = stationary_sample(10000U);
    assert(vp_ekf_predict_imu(&ekf, &sample) == VP_RESULT_OK);
    assert(vp_ekf_get_output(&ekf, &output) == VP_RESULT_OK);
    assert(output.health == VP_EKF_HEALTH_HEALTHY);
    assert(output.sample_time_us == 10000U);
    assert(fabsf(output.nominal.position_ned_m.z) < 0.00001f);
    assert(fabsf(output.nominal.velocity_ned_m_s.z) < 0.00001f);
    assert(fabsf(output.nominal.attitude_body_to_ned.w - 1.0f) < 0.00001f);
    assert(output.marginal_stddev[0] > 0.0f);
}

static void test_gyro_prediction_and_timestamp_rejection(void)
{
    vp_ekf_t ekf;
    vp_ekf_output_t output;
    vp_imu_sample_t sample;
    initialize(&ekf);

    sample = stationary_sample(10000U);
    assert(vp_ekf_predict_imu(&ekf, &sample) == VP_RESULT_OK);
    sample = stationary_sample(20000U);
    sample.angular_rate_body_frd_rad_s.z = 1.0f;
    assert(vp_ekf_predict_imu(&ekf, &sample) == VP_RESULT_OK);
    assert(vp_ekf_get_output(&ekf, &output) == VP_RESULT_OK);
    assert(fabsf(output.nominal.attitude_body_to_ned.z - 0.005f) < 0.0001f);

    assert(vp_ekf_predict_imu(&ekf, &sample) == VP_RESULT_DATA_INVALID);
    assert(ekf.last_imu_time_us == 20000U);
    assert(ekf.health == VP_EKF_HEALTH_DEGRADED);
    sample = stationary_sample(30000U);
    assert(vp_ekf_predict_imu(&ekf, &sample) == VP_RESULT_OK);
    assert(ekf.health == VP_EKF_HEALTH_HEALTHY);
    assert(ekf.rejected_imu_samples == 1U);
}

static void test_invalid_initialization_rejected(void)
{
    vp_ekf_t ekf;
    vp_ekf_config_t config = make_config();
    vp_ekf_nominal_state_t initial = make_initial_state();
    float covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        covariance[i] = 1.0f;
    }
    initial.attitude_body_to_ned.w = 0.0f;
    assert(vp_ekf_initialize(&config, &initial, covariance, 0U, &ekf) ==
           VP_RESULT_DATA_INVALID);
}

static void test_aligned_position_update_and_innovation_rejection(void)
{
    vp_ekf_t ekf;
    vp_ekf_output_t output;
    const vp_vec3f_t observation = {1.0f, -2.0f, 0.5f};
    const vp_vec3f_t variance = {0.25f, 0.25f, 0.25f};
    const vp_vec3f_t outlier = {100.0f, 0.0f, 0.0f};
    initialize(&ekf);
    assert(vp_ekf_update_position_ned(&ekf, 0U, observation, variance) ==
           VP_RESULT_OK);
    assert(vp_ekf_get_output(&ekf, &output) == VP_RESULT_OK);
    assert(fabsf(output.nominal.position_ned_m.x - 0.8f) < 0.0001f);
    assert(fabsf(output.nominal.position_ned_m.y + 1.6f) < 0.0001f);
    assert(output.marginal_stddev[0] < 1.0f);

    assert(vp_ekf_update_position_ned(&ekf, 0U, outlier, variance) ==
           VP_RESULT_DATA_INVALID);
    assert(ekf.rejected_gnss_position_updates == 1U);
    assert(fabsf(ekf.nominal.position_ned_m.x - 0.8f) < 0.0001f);
    assert(ekf.health == VP_EKF_HEALTH_DEGRADED);

    assert(vp_ekf_update_position_ned(&ekf, 1U, observation, variance) ==
           VP_RESULT_DATA_INVALID);
    assert(ekf.rejected_gnss_position_updates == 2U);
}

static void test_aligned_velocity_update(void)
{
    vp_ekf_t ekf;
    const vp_vec3f_t observation = {2.0f, -1.0f, 0.5f};
    const vp_vec3f_t variance = {0.25f, 0.25f, 0.25f};
    initialize(&ekf);
    assert(vp_ekf_update_velocity_ned(&ekf, 0U, observation, variance) ==
           VP_RESULT_OK);
    assert(fabsf(ekf.nominal.velocity_ned_m_s.x - 1.6f) < 0.0001f);
    assert(fabsf(ekf.nominal.velocity_ned_m_s.y + 0.8f) < 0.0001f);
    assert(fabsf(ekf.nominal.velocity_ned_m_s.z - 0.4f) < 0.0001f);
    assert(ekf.health == VP_EKF_HEALTH_HEALTHY);
}

static void test_aligned_scalar_down_position_update(void)
{
    vp_ekf_t ekf;
    initialize(&ekf);
    assert(vp_ekf_update_down_position_ned(&ekf, 0U, 2.0f, 0.25f) ==
           VP_RESULT_OK);
    assert(fabsf(ekf.nominal.position_ned_m.z - 1.6f) < 0.0001f);
    assert(fabsf(ekf.nominal.position_ned_m.x) < 0.0001f);
    assert(fabsf(ekf.nominal.position_ned_m.y) < 0.0001f);
    assert(ekf.covariance[2][2] < 1.0f);
    assert(vp_ekf_update_down_position_ned(&ekf, 0U, 100.0f, 0.25f) ==
           VP_RESULT_DATA_INVALID);
    assert(ekf.rejected_baro_altitude_updates == 1U);
}

static void test_non_positive_definite_covariance_faults(void)
{
    vp_ekf_t ekf;
    const vp_vec3f_t observation = {0.0f, 0.0f, 0.0f};
    const vp_vec3f_t variance = {1.0f, 1.0f, 1.0f};
    initialize(&ekf);
    ekf.covariance[0][1] = 1.1f;
    ekf.covariance[1][0] = 1.1f;
    assert(vp_ekf_update_position_ned(&ekf, 0U, observation, variance) ==
           VP_RESULT_DATA_INVALID);
    assert(ekf.health == VP_EKF_HEALTH_FAULT);
    /* A failed candidate update does not commit its covariance. */
    assert(ekf.covariance[0][0] == 1.0f);
}

int main(void)
{
    test_stationary_prediction_and_covariance_output();
    test_gyro_prediction_and_timestamp_rejection();
    test_invalid_initialization_rejected();
    test_aligned_position_update_and_innovation_rejection();
    test_aligned_velocity_update();
    test_aligned_scalar_down_position_update();
    test_non_positive_definite_covariance_faults();
    return 0;
}
