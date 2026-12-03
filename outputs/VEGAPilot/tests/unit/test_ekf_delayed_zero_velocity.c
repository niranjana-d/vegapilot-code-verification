#include <assert.h>
#include <string.h>

#include "zero_velocity_ekf_binding.h"

static vp_ekf_config_t make_ekf_config(float zero_velocity_gate)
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
    config.maximum_imu_angular_rate_rad_s = 100.0f;
    config.maximum_imu_specific_force_m_s2 = 100.0f;
    config.maximum_gnss_position_innovation_squared = 25.0f;
    config.maximum_gnss_velocity_innovation_squared = 25.0f;
    config.maximum_baro_altitude_innovation_squared = 25.0f;
    config.maximum_stationary_velocity_innovation_squared = zero_velocity_gate;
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

static vp_imu_sample_t make_imu(vp_time_us_t time_us)
{
    vp_imu_sample_t sample;
    memset(&sample, 0, sizeof(sample));
    sample.header.sample_time_us = time_us;
    sample.header.timestamp_valid = true;
    sample.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    sample.acceleration_body_frd_m_s2.z = -9.80665f;
    return sample;
}

static void prepare_history(vp_ekf_t *ekf,
                            vp_ekf_history_t *history,
                            vp_ekf_history_entry_t entries[4],
                            float zero_velocity_gate)
{
    vp_ekf_config_t config = make_ekf_config(zero_velocity_gate);
    vp_ekf_nominal_state_t initial;
    float initial_covariance[VP_EKF_ERROR_STATE_SIZE];
    vp_imu_sample_t sample;
    uint32_t i;
    memset(&initial, 0, sizeof(initial));
    initial.attitude_body_to_ned.w = 1.0f;
    initial.velocity_ned_m_s.x = 1.0f;
    for (i = 0U; i < VP_EKF_ERROR_STATE_SIZE; i++) {
        initial_covariance[i] = 1.0f;
    }
    memset(entries, 0, 4U * sizeof(entries[0]));
    assert(vp_ekf_initialize(&config, &initial, initial_covariance, 0U, ekf) ==
           VP_RESULT_OK);
    assert(vp_ekf_history_init(history, entries, 4U) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
    sample = make_imu(10000U);
    assert(vp_ekf_predict_imu(ekf, &sample) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
    sample = make_imu(20000U);
    assert(vp_ekf_predict_imu(ekf, &sample) == VP_RESULT_OK);
    assert(vp_ekf_history_record(history, ekf) == VP_RESULT_OK);
}

static vp_sensor_health_snapshot_t make_health(void)
{
    vp_sensor_health_snapshot_t health;
    memset(&health, 0, sizeof(health));
    health.status = VP_SENSOR_HEALTH_HEALTHY;
    health.last_result = VP_RESULT_OK;
    health.has_sample = true;
    health.sample_time_us = 10000U;
    health.sample_age_us = 100U;
    health.last_valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    return health;
}

static vp_zero_velocity_ekf_binding_config_t make_binding_config(void)
{
    const vp_zero_velocity_ekf_binding_config_t config = {
        0.25f, 9.80665f, 2.0f, 0.5f, 1000U
    };
    return config;
}

static void test_delayed_zero_velocity_replays_matching_confirmed_sample(void)
{
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    vp_ekf_history_snapshot_t snapshot;
    vp_zero_velocity_ekf_binding_t binding;
    vp_zero_velocity_ekf_binding_output_t output;
    vp_zero_velocity_ekf_binding_config_t config = make_binding_config();
    vp_imu_sample_t sample = make_imu(10000U);
    vp_sensor_health_snapshot_t health = make_health();

    prepare_history(&ekf, &history, entries, 25.0f);
    assert(vp_zero_velocity_ekf_binding_init(&binding, &config) ==
           VP_RESULT_OK);
    assert(vp_zero_velocity_ekf_binding_apply_delayed(
               &binding, &sample, &health, true, &history, &ekf, staging,
               4U, &output) == VP_RESULT_OK);
    assert(output.applied);
    assert(ekf.last_imu_time_us == 20000U);
    assert(ekf.nominal.velocity_ned_m_s.x < 1.0f);
    assert(vp_ekf_history_get(&history, 10000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 1U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_ZERO_VELOCITY);
}

static void test_rejects_unconfirmed_stale_and_nonmatching_samples(void)
{
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging[4];
    vp_zero_velocity_ekf_binding_t binding;
    vp_zero_velocity_ekf_binding_output_t output;
    vp_zero_velocity_ekf_binding_config_t config = make_binding_config();
    vp_imu_sample_t sample = make_imu(10000U);
    vp_sensor_health_snapshot_t health = make_health();

    prepare_history(&ekf, &history, entries, 25.0f);
    assert(vp_zero_velocity_ekf_binding_init(&binding, &config) ==
           VP_RESULT_OK);
    assert(vp_zero_velocity_ekf_binding_apply_delayed(
               &binding, &sample, &health, false, &history, &ekf, staging,
               4U, &output) == VP_RESULT_NOT_READY);
    health.sample_age_us = 2000U;
    assert(vp_zero_velocity_ekf_binding_apply_delayed(
               &binding, &sample, &health, true, &history, &ekf, staging,
               4U, &output) == VP_RESULT_NOT_READY);
    health = make_health();
    sample.angular_rate_body_frd_rad_s.x = 0.1f;
    assert(vp_zero_velocity_ekf_binding_apply_delayed(
               &binding, &sample, &health, true, &history, &ekf, staging,
               4U, &output) == VP_RESULT_DATA_INVALID);
}

static void test_rejected_delayed_zero_velocity_is_transactional(void)
{
    vp_ekf_t ekf;
    vp_ekf_t ekf_before;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t entries_before[4];
    vp_ekf_history_entry_t staging[4];
    vp_zero_velocity_ekf_binding_t binding;
    vp_zero_velocity_ekf_binding_output_t output;
    vp_zero_velocity_ekf_binding_config_t config = make_binding_config();
    vp_imu_sample_t sample = make_imu(10000U);
    vp_sensor_health_snapshot_t health = make_health();

    prepare_history(&ekf, &history, entries, 0.01f);
    assert(vp_zero_velocity_ekf_binding_init(&binding, &config) ==
           VP_RESULT_OK);
    memcpy(&ekf_before, &ekf, sizeof(ekf_before));
    memcpy(entries_before, entries, sizeof(entries_before));
    assert(vp_zero_velocity_ekf_binding_apply_delayed(
               &binding, &sample, &health, true, &history, &ekf, staging,
               4U, &output) == VP_RESULT_DATA_INVALID);
    assert(!output.applied);
    assert(memcmp(&ekf, &ekf_before, sizeof(ekf_before)) == 0);
    assert(memcmp(entries, entries_before, sizeof(entries_before)) == 0);
}

static void test_current_zero_velocity_update_can_be_journaled_atomically(void)
{
    vp_ekf_t ekf;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging_entry;
    vp_ekf_history_snapshot_t snapshot;
    vp_zero_velocity_ekf_binding_t binding;
    vp_zero_velocity_ekf_binding_output_t output;
    vp_zero_velocity_ekf_binding_config_t config = make_binding_config();
    vp_imu_sample_t sample = make_imu(20000U);
    vp_sensor_health_snapshot_t health = make_health();

    prepare_history(&ekf, &history, entries, 25.0f);
    health.sample_time_us = sample.header.sample_time_us;
    assert(vp_zero_velocity_ekf_binding_init(&binding, &config) ==
           VP_RESULT_OK);
    assert(vp_zero_velocity_ekf_binding_apply_recorded(
               &binding, &sample, &health, true, &history, &ekf,
               &staging_entry, &output) == VP_RESULT_OK);
    assert(output.applied);
    assert(vp_ekf_history_get(&history, 20000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.event_count == 1U);
    assert(snapshot.events[0].type == VP_EKF_HISTORY_EVENT_ZERO_VELOCITY);
    assert(snapshot.output.nominal.velocity_ned_m_s.x ==
           ekf.nominal.velocity_ned_m_s.x);
}

static void test_current_zero_velocity_journal_overflow_does_not_apply(void)
{
    vp_ekf_t ekf;
    vp_ekf_t ekf_before;
    vp_ekf_history_t history;
    vp_ekf_history_entry_t entries[4];
    vp_ekf_history_entry_t staging_entry;
    vp_ekf_history_event_t event = {0};
    vp_ekf_history_snapshot_t snapshot;
    vp_zero_velocity_ekf_binding_t binding;
    vp_zero_velocity_ekf_binding_output_t output;
    vp_zero_velocity_ekf_binding_config_t config = make_binding_config();
    vp_imu_sample_t sample = make_imu(20000U);
    vp_sensor_health_snapshot_t health = make_health();
    uint32_t i;

    prepare_history(&ekf, &history, entries, 25.0f);
    health.sample_time_us = sample.header.sample_time_us;
    assert(vp_zero_velocity_ekf_binding_init(&binding, &config) ==
           VP_RESULT_OK);
    event.type = VP_EKF_HISTORY_EVENT_ZERO_VELOCITY;
    event.scalar_variance = config.velocity_variance_m2_s2;
    for (i = 0U; i < VP_EKF_HISTORY_MAX_EVENTS_PER_EPOCH; i++) {
        assert(vp_ekf_history_append_event(&history, 20000U, &event) ==
               VP_RESULT_OK);
    }
    memcpy(&ekf_before, &ekf, sizeof(ekf_before));
    assert(vp_zero_velocity_ekf_binding_apply_recorded(
               &binding, &sample, &health, true, &history, &ekf,
               &staging_entry, &output) == VP_RESULT_NOT_READY);
    assert(!output.applied);
    assert(memcmp(&ekf, &ekf_before, sizeof(ekf_before)) == 0);
    assert(vp_ekf_history_get(&history, 20000U, &snapshot) == VP_RESULT_OK);
    assert(snapshot.events_truncated);
}

int main(void)
{
    test_delayed_zero_velocity_replays_matching_confirmed_sample();
    test_rejects_unconfirmed_stale_and_nonmatching_samples();
    test_rejected_delayed_zero_velocity_is_transactional();
    test_current_zero_velocity_update_can_be_journaled_atomically();
    test_current_zero_velocity_journal_overflow_does_not_apply();
    return 0;
}
