#include <assert.h>
#include <math.h>
#include <string.h>

#include "compass_yaw_ekf_binding.h"
#include "ekf_history.h"

static vp_ekf_config_t make_ekf_config(void)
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
    config.maximum_imu_angular_rate_rad_s = 1000.0f;
    config.maximum_imu_specific_force_m_s2 = 1000.0f;
    config.maximum_gnss_position_innovation_squared = 25.0f;
    config.maximum_gnss_velocity_innovation_squared = 25.0f;
    config.maximum_baro_altitude_innovation_squared = 25.0f;
    config.maximum_stationary_velocity_innovation_squared = 25.0f;
    config.maximum_compass_yaw_innovation_squared = 1.0f;
    config.maximum_position_norm_m = 1000000.0f;
    config.maximum_velocity_norm_m_s = 10000.0f;
    config.maximum_gyro_bias_norm_rad_s = 1000.0f;
    config.maximum_accel_bias_norm_m_s2 = 10000.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        config.maximum_covariance_diagonal[i] = 1000.0f;
    }
    return config;
}

static vp_imu_sample_t make_imu(vp_time_us_t sample_time_us,
                                float roll_rate_rad_s)
{
    vp_imu_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = sample_time_us;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sample.angular_rate_body_frd_rad_s.x = roll_rate_rad_s;
    sample.acceleration_body_frd_m_s2.z = -9.80665f;
    return sample;
}

static void prepare_replay_history(
    vp_ekf_t *ekf,
    vp_ekf_history_t *history,
    vp_ekf_history_entry_t history_entries[4])
{
    vp_ekf_config_t config = make_ekf_config();
    vp_ekf_nominal_state_t initial;
    vp_ekf_history_event_t prior_event = {0};
    vp_imu_sample_t imu;
    float initial_covariance[VP_EKF_ERROR_STATE_SIZE];
    uint32_t i;
    memset(&initial, 0, sizeof(initial));
    initial.attitude_body_to_ned.w = 1.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        initial_covariance[i] = 1.0f;
    }
    assert(vp_ekf_initialize(&config, &initial, initial_covariance, 0U, ekf) ==
           VP_RESULT_OK);
    memset(history_entries, 0, 4U * sizeof(history_entries[0]));
    assert(vp_ekf_history_init(history, history_entries, 4U) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);

    imu = make_imu(10000U, 10.0f);
    assert(vp_ekf_predict_imu(ekf, &imu) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
    assert(vp_ekf_update_down_position_ned(ekf, 10000U, 0.0f, 1.0f) ==
           VP_RESULT_OK);
    prior_event.type = VP_EKF_HISTORY_EVENT_DOWN_POSITION;
    prior_event.scalar_measurement = 0.0f;
    prior_event.scalar_variance = 1.0f;
    assert(vp_ekf_history_append_event(history, 10000U, &prior_event) ==
           VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);

    imu = make_imu(20000U, 40.0f);
    assert(vp_ekf_predict_imu(ekf, &imu) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
}

static void test_calibrated_delayed_compass_uses_retained_attitude(void)
{
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[4];
    vp_ekf_history_entry_t staging_entries[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_compass_yaw_ekf_binding_t binding;
    vp_compass_yaw_ekf_binding_output_t output;
    vp_compass_sample_t sample;
    vp_sensor_health_snapshot_t health;
    vp_compass_heading_config_t heading_config;
    const vp_compass_yaw_ekf_binding_config_t binding_config = {
        0.1f, 1000U, 100.0f
    };
    float expected_historical_yaw;
    float mismatched_live_attitude_yaw;

    prepare_replay_history(&ekf, &history, history_entries);
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 10000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_COMPASS_HAS_FIELD;
    sample.magnetic_field_body_frd_u_t.x = 20.0f;
    sample.magnetic_field_body_frd_u_t.z = 20.0f;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = sample.header.sample_time_us;
    health.sample_age_us = 100U;
    health.last_valid_fields = VP_COMPASS_HAS_FIELD;
    memset(&heading_config, 0, sizeof(heading_config));
    heading_config.soft_iron_matrix[0][0] = 1.0f;
    heading_config.soft_iron_matrix[1][1] = 1.0f;
    heading_config.soft_iron_matrix[2][2] = 1.0f;
    heading_config.minimum_horizontal_field_u_t = 1.0f;
    heading_config.maximum_field_magnitude_u_t = 100.0f;

    assert(vp_compass_yaw_ekf_binding_init(&binding, &binding_config) ==
           VP_RESULT_OK);
    assert(vp_ekf_history_get(&history, sample.header.sample_time_us,
                              &snapshot) == VP_RESULT_OK);
    assert(vp_compass_heading_compute_with_attitude(
               &heading_config, &sample, sample.header.sample_time_us,
               &snapshot.output.nominal.attitude_body_to_ned,
               &expected_historical_yaw) == VP_RESULT_OK);
    assert(vp_compass_heading_compute_with_attitude(
               &heading_config, &sample, sample.header.sample_time_us,
               &ekf.nominal.attitude_body_to_ned,
               &mismatched_live_attitude_yaw) == VP_RESULT_OK);
    assert(fabsf(expected_historical_yaw - mismatched_live_attitude_yaw) >
           0.1f);

    assert(vp_compass_yaw_ekf_binding_apply_calibrated_delayed(
               &binding, &heading_config, &sample, &health, &history, &ekf,
               staging_entries, 4U, &output) == VP_RESULT_OK);
    assert(output.applied);
    assert(fabsf(output.yaw_rad - expected_historical_yaw) < 0.00001f);
    assert(ekf.last_imu_time_us == 20000U);
    assert(vp_ekf_history_get(&history, sample.header.sample_time_us,
                              &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 2U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_COMPASS_YAW);
    assert(snapshot.events[1].type == VP_EKF_HISTORY_EVENT_DOWN_POSITION);
}

static void test_rejected_delayed_yaw_preserves_live_state_and_history(void)
{
    vp_ekf_t ekf;
    vp_ekf_t ekf_before;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[4];
    vp_ekf_history_entry_t history_before[4];
    vp_ekf_history_entry_t staging_entries[4];
    vp_compass_yaw_ekf_binding_t binding;
    vp_compass_yaw_ekf_binding_output_t output;
    vp_compass_sample_t sample;
    vp_sensor_health_snapshot_t health;
    const vp_compass_yaw_ekf_binding_config_t binding_config = {
        0.01f, 1000U, 100.0f
    };

    prepare_replay_history(&ekf, &history, history_entries);
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 10000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_COMPASS_HAS_FIELD;
    sample.magnetic_field_body_frd_u_t.x = 20.0f;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = sample.header.sample_time_us;
    health.sample_age_us = 100U;
    health.last_valid_fields = VP_COMPASS_HAS_FIELD;
    assert(vp_compass_yaw_ekf_binding_init(&binding, &binding_config) ==
           VP_RESULT_OK);

    memcpy(&ekf_before, &ekf, sizeof(ekf));
    memcpy(history_before, history_entries, sizeof(history_before));
    assert(vp_compass_yaw_ekf_binding_apply_delayed(
               &binding, &sample, &health, 3.0f, &history, &ekf,
               staging_entries, 4U, &output) == VP_RESULT_DATA_INVALID);
    assert(!output.applied);
    assert(memcmp(&ekf, &ekf_before, sizeof(ekf)) == 0);
    assert(memcmp(history_entries, history_before, sizeof(history_before)) ==
           0);
}

static void test_current_compass_update_can_be_committed_with_journal(void)
{
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t history_entries[4];
    vp_ekf_history_entry_t staging_entry;
    vp_ekf_history_snapshot_t snapshot;
    vp_compass_yaw_ekf_binding_t binding;
    vp_compass_yaw_ekf_binding_output_t output;
    vp_compass_sample_t sample;
    vp_sensor_health_snapshot_t health;
    const vp_compass_yaw_ekf_binding_config_t binding_config = {
        0.1f, 1000U, 100.0f
    };

    prepare_replay_history(&ekf, &history, history_entries);
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = 20000U;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_COMPASS_HAS_FIELD;
    sample.magnetic_field_body_frd_u_t.x = 20.0f;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = sample.header.sample_time_us;
    health.sample_age_us = 100U;
    health.last_valid_fields = VP_COMPASS_HAS_FIELD;
    assert(vp_compass_yaw_ekf_binding_init(&binding, &binding_config) ==
           VP_RESULT_OK);
    assert(vp_compass_yaw_ekf_binding_apply_recorded(
               &binding, &sample, &health, 0.0f, &history, &ekf,
               &staging_entry, &output) == VP_RESULT_OK);
    assert(output.applied);
    assert(vp_ekf_history_get(&history, sample.header.sample_time_us,
                              &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 1U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_COMPASS_YAW);
}

int main(void)
{
    test_calibrated_delayed_compass_uses_retained_attitude();
    test_rejected_delayed_yaw_preserves_live_state_and_history();
    test_current_compass_update_can_be_committed_with_journal();
    return 0;
}
